#!/usr/bin/env python3
"""CS3R — pre-publication dynamic feasibility of the CONTROLLER-INTERPOLATED
reference, not of the published waypoint velocities.

NAMING. **CS3R** is the recovery of **CS3** (virtual keep-out zones). Nothing
here belongs to the historical **CS0.3** (`cs03_*`) and nothing here is
modified by this module.

WHY THIS MODULE EXISTS
    The frozen CS3 campaign aborted `Z4_rep1` six milliseconds after its
    first publication on the inherited 0.5 rad/s reference-velocity threshold
    (`evidence/cs3_zones_campaign_20261129_134906/runs/Z4_rep1/`). Every
    frozen pre-publication guard passed. `cs03_common.assert_plan_within_
    envelope` reported `commanded_abs_vel_max` of
    `[0.094, 0.063, 0.078, 0.063, 0.047, 0.109] rad/s`, all far under the
    threshold, because it inspects **waypoint** velocities. The velocity that
    actually aborted the run is the controller's own cubic-Hermite
    interpolation between the robot's ACTUAL state at adoption and the
    chunk's first waypoint, which no waypoint-level maximum can observe.

    This module computes that interpolated reference velocity exactly, for
    every segment the controller will interpolate, and refuses a plan whose
    predicted reference velocity reaches the inherited abort threshold.

WHAT IS CHECKED, AND WHY EACH PIECE IS NEEDED
    1. the ADOPTION BLEND from the actual start state to the first waypoint
       — this is the segment the frozen Z4 construction got wrong;
    2. the INTERIOR segments between consecutive waypoints, including their
       interior extrema, which a sampled maximum can straddle;
    3. REPLACEMENT transitions, i.e. each chunk adopted from the reference
       state the preceding chunk occupies at the replacement instant, over
       the same adoption-jitter grid the geometric filter already evaluates;
    4. the PREPOSITIONING transition, when one is published;
    5. the FALLBACK trajectory, adopted from the reference state at the
       rejection instant.

THE BOUND IS EXACT, NOT SAMPLED
    `ros2_controllers` 4.40.1 interpolates each pair of trajectory points
    with a cubic Hermite in position and velocity (`trajectory.cpp`,
    `interpolate_between_points`). On one segment the interpolant's velocity
    is therefore a QUADRATIC in the normalised segment coordinate, so its
    extremum over the segment is available in closed form: the two endpoints
    plus at most one interior stationary point. `hermite_velocity_bound`
    returns that exact per-joint maximum. A dense sampled maximum is reported
    alongside it only as a cross-check; the decision uses the exact bound,
    which can never under-report.

HOW THE MODEL COMPARES WITH THE ONE MEASUREMENT THAT EXISTS
    OBSERVED FACT. `Z4_rep1`'s controller-state CSV holds five rows. The
    last three are the adopted trajectory, at reported
    `reference.time_from_start` 0.000, 0.002 and 0.004 s with reference
    velocities 0.234695, 0.450614 and 0.647758 rad/s, after which the runner
    aborted at sim 59.778.

    OBSERVED FACT. This model, applied to the same frozen construction,
    gives 0.000000, 0.253440, 0.485759 and 0.696958 rad/s at reported
    0.000/0.002/0.004/0.006 s. Comparing each measured value with the model
    one reported period later -- 0.234695 vs 0.253440, 0.450614 vs 0.485759,
    0.647758 vs 0.696958 -- the model is 7.4 to 7.6 % ABOVE the measurement
    on all three samples, i.e. conservative on every one.

    HYPOTHESIS, NOT TESTED. The residual is close to constant, and the three
    measured values are reproduced to within 2.4e-5 rad/s by the same model
    evaluated at 1.846, 3.686 and 5.516 ms. Both readings are consistent
    with the reported `time_from_start` grid lagging the state it accompanies
    by roughly one 2 ms control period. Confirming that would need a
    controller-source audit or an instrumented run; neither was done, and
    the gate does not depend on it either way.

    WHAT THE MEASUREMENT CANNOT SHOW. The abort fired 5.5 ms into a 50 ms
    segment whose exact peak is at 25 ms, so 0.647758 rad/s is a LOWER bound
    on what that segment would have commanded, not its maximum. The
    measurement therefore cannot contradict this model's 1.650017 rad/s peak
    for the frozen Z4 blend, and does not.

    One run is not a validated model and is not presented as one. The claim
    is only that on the single measured case the exact bound sits at or above
    the measurement, which is the safe direction for a refusal gate.
    `cs3r_selftest.py` pins the comparison so it cannot drift silently.

NOT CLAIMED
    This is plan-preparation-time validation of the COMMANDED reference. It
    is not a guarantee about measured joint velocity, which depends on the
    controller's feedback terms and the simulated dynamics, and it is not a
    real-time monitor. The live 0.5 rad/s abort in `cs03_run_condition.run_one`
    remains the thing that stops a bad run, unchanged.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import cs03_common as C
import cs3_filter as F

N = len(C.ARM_JOINTS)

#: The reference-velocity abort threshold the frozen CS3 campaign passed to
#: `cs03_run_condition.run_one` (`abort_velocity_rad_s=0.5`). CS3R does NOT
#: change it; this module only makes it checkable before publication.
REFERENCE_VELOCITY_ABORT_RAD_S = 0.5

#: Resolution of the sampled cross-check. The same 2 ms control period the
#: geometric filter samples at, so the two reports are commensurate.
CROSS_CHECK_DT_S = F.SAMPLE_DT_S


def _six(values, name: str) -> np.ndarray:
    vector = np.asarray(values, float)
    if vector.shape != (N,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must be six finite values")
    return vector


def hermite_velocity_bound(q0, v0, q1, v1, duration_s: float) -> dict:
    """Exact per-joint max |velocity| of one controller cubic Hermite segment.

    With `s = t / duration` on [0, 1] the interpolant is

        p(s) = q0 + v0*h*s + a2*s^2 + a3*s^3
        a2   = 3*(q1-q0) - (2*v0 + v1)*h
        a3   = -2*(q1-q0) + (v0 + v1)*h

    so `dp/dt = (v0*h + 2*a2*s + 3*a3*s^2) / h` is quadratic in `s`. Its
    extremum over the closed segment is attained at `s = 0`, at `s = 1`, or
    at the single stationary point `s* = -a2 / (3*a3)` when that lies
    strictly inside (0, 1). All three are evaluated, so the returned maximum
    is exact rather than sampled.
    """
    h = float(duration_s)
    if not math.isfinite(h) or h <= 0.0:
        raise ValueError("segment duration must be finite and positive")
    q0, v0, q1, v1 = (_six(x, name) for x, name in
                      ((q0, "q0"), (v0, "v0"), (q1, "q1"), (v1, "v1")))
    delta = q1 - q0
    a2 = 3.0 * delta - (2.0 * v0 + v1) * h
    a3 = -2.0 * delta + (v0 + v1) * h

    def speed(s: np.ndarray) -> np.ndarray:
        return (v0 * h + 2.0 * a2 * s + 3.0 * a3 * s * s) / h

    with np.errstate(divide="ignore", invalid="ignore"):
        root = np.where(np.abs(a3) > 0.0, -a2 / (3.0 * a3), np.nan)
    interior = np.isfinite(root) & (root > 0.0) & (root < 1.0)
    stationary = np.where(interior, root, 0.0)

    at_start, at_end = np.abs(v0), np.abs(v1)
    at_interior = np.where(interior, np.abs(speed(stationary)), -np.inf)
    stacked = np.stack((at_start, at_end, at_interior))          # (3, N)
    which = np.argmax(stacked, axis=0)
    per_joint = stacked[which, np.arange(N)]
    offsets = np.stack((np.zeros(N), np.full(N, h), stationary * h))
    at_time = offsets[which, np.arange(N)]
    worst = int(np.argmax(per_joint))
    return dict(
        duration_s=h,
        per_joint_max_abs_vel_rad_s=per_joint.tolist(),
        max_abs_vel_rad_s=float(per_joint[worst]),
        max_abs_vel_joint=C.ARM_JOINTS[worst],
        max_abs_vel_at=("start", "end", "interior")[int(which[worst])],
        max_abs_vel_time_s=float(at_time[worst]),
        interior_extremum_used=[bool(x) for x in interior],
        start_abs_vel_rad_s=at_start.tolist(),
        end_abs_vel_rad_s=at_end.tolist(),
        step_rad=np.abs(delta).tolist(),
        implied_mean_abs_vel_rad_s=(np.abs(delta) / h).tolist(),
    )


def trajectory_velocity_bound(start_positions, start_velocities, waypoints,
                              *, label: str = "") -> dict:
    """Exact max |interpolated reference velocity| over a whole trajectory.

    `start_positions`/`start_velocities` are the controller's ACTUAL reference
    state at the instant the trajectory is adopted. The first segment is the
    adoption blend from that state to `waypoints[0]`; the rest are the
    trajectory's own interior segments. Nothing here uses the published
    waypoint velocities as the answer -- they are only the endpoint
    constraints of the segments that are evaluated.
    """
    if not waypoints:
        raise ValueError("a trajectory must have at least one waypoint")
    segments = []
    previous_t = 0.0
    previous_q = _six(start_positions, "start positions")
    previous_v = _six(start_velocities, "start velocities")
    for order, point in enumerate(waypoints):
        t = float(point.time_from_start_s)
        if not math.isfinite(t) or t <= previous_t:
            raise ValueError(f"waypoint {order} time {t} does not increase "
                             f"past {previous_t}")
        bound = hermite_velocity_bound(previous_q, previous_v, point.positions,
                                       point.velocities, t - previous_t)
        bound["segment"] = ("adoption_blend" if order == 0
                            else f"interior[{order - 1}->{order}]")
        bound["t_begin_s"], bound["t_end_s"] = previous_t, t
        segments.append(bound)
        previous_t = t
        previous_q = _six(point.positions, f"waypoint {order} positions")
        previous_v = _six(point.velocities, f"waypoint {order} velocities")
    worst = max(range(len(segments)),
                key=lambda i: segments[i]["max_abs_vel_rad_s"])
    adoption = segments[0]
    return dict(
        label=label,
        max_abs_vel_rad_s=segments[worst]["max_abs_vel_rad_s"],
        max_abs_vel_joint=segments[worst]["max_abs_vel_joint"],
        max_abs_vel_segment=segments[worst]["segment"],
        max_abs_vel_time_s=(segments[worst]["t_begin_s"]
                            + segments[worst]["max_abs_vel_time_s"]),
        adoption_blend_max_abs_vel_rad_s=adoption["max_abs_vel_rad_s"],
        adoption_step_rad=adoption["step_rad"],
        adoption_max_step_rad=float(max(adoption["step_rad"])),
        adoption_implied_mean_abs_vel_rad_s=adoption["implied_mean_abs_vel_rad_s"],
        interior_max_abs_vel_rad_s=(
            max(s["max_abs_vel_rad_s"] for s in segments[1:])
            if len(segments) > 1 else 0.0),
        segment_count=len(segments),
        segments=segments,
    )


def _dense_max_abs_vel(candidate: F.Candidate, start: F.StartState,
                       dt: float = CROSS_CHECK_DT_S) -> float:
    """Sampled cross-check of the exact bound, using the SAME interpolation
    routine the geometric filter already applies. Reported, never decisive:
    a sampled maximum can straddle an interior extremum, which is exactly why
    `hermite_velocity_bound` is closed-form."""
    _, _, speeds = F.interpolate_candidate(candidate, start, dt)
    return float(np.max(np.abs(speeds)))


def candidate_velocity_bound(candidate: F.Candidate, *,
                             label: str = "",
                             include_jitter: bool = True) -> dict:
    """Exact velocity bound of a candidate over EVERY adoption state it may
    be adopted from: its nominal start plus, when `include_jitter`, each
    reference state inside the declared adoption-jitter window. The geometric
    filter certifies clearance over that same set of start states, so the
    dynamic check covers exactly the same adoption grid and no more."""
    starts = (candidate.start_states() if include_jitter else (candidate.start,))
    per_start = []
    for order, start in enumerate(starts):
        report = trajectory_velocity_bound(
            start.positions, start.velocities, candidate.waypoints,
            label=f"{label or candidate.case}#{candidate.index}"
                  f"[start {order}]")
        report["start"] = start.as_dict()
        per_start.append(report)
    worst = max(range(len(per_start)),
                key=lambda i: per_start[i]["max_abs_vel_rad_s"])
    return dict(
        label=label or f"{candidate.case}#{candidate.index}",
        case=candidate.case, index=candidate.index,
        start_states_evaluated=len(per_start),
        max_abs_vel_rad_s=per_start[worst]["max_abs_vel_rad_s"],
        max_abs_vel_joint=per_start[worst]["max_abs_vel_joint"],
        max_abs_vel_segment=per_start[worst]["max_abs_vel_segment"],
        worst_start_index=worst,
        worst_start=per_start[worst]["start"],
        adoption_max_step_rad=max(r["adoption_max_step_rad"] for r in per_start),
        adoption_blend_max_abs_vel_rad_s=max(
            r["adoption_blend_max_abs_vel_rad_s"] for r in per_start),
        interior_max_abs_vel_rad_s=max(
            r["interior_max_abs_vel_rad_s"] for r in per_start),
        dense_cross_check_max_abs_vel_rad_s=_dense_max_abs_vel(
            candidate, starts[worst]),
        dense_cross_check_dt_s=CROSS_CHECK_DT_S,
        per_start=per_start,
    )


def feasibility(report: dict,
                limit_rad_s: float = REFERENCE_VELOCITY_ABORT_RAD_S) -> dict:
    """Decide one velocity report against the INHERITED abort threshold.

    `limit_rad_s` defaults to the frozen 0.5 rad/s and CS3R never passes
    anything else. A report whose exact bound reaches the threshold is
    infeasible: the live runner aborts at `> limit`, so a plan predicted to
    touch it has no margin at all and is refused before publication.
    """
    if not math.isfinite(limit_rad_s) or limit_rad_s <= 0.0:
        raise ValueError("velocity limit must be finite and positive")
    peak = float(report["max_abs_vel_rad_s"])
    return dict(
        label=report.get("label", ""),
        limit_rad_s=float(limit_rad_s),
        max_abs_vel_rad_s=peak,
        utilisation=peak / float(limit_rad_s),
        margin_rad_s=float(limit_rad_s) - peak,
        feasible=bool(peak < limit_rad_s),
        commanded_velocity_limit_rad_s=C.LIMIT_VEL_RAD_S,
        within_commanded_velocity_limit=bool(peak <= C.LIMIT_VEL_RAD_S),
        max_abs_vel_joint=report.get("max_abs_vel_joint"),
        max_abs_vel_segment=report.get("max_abs_vel_segment"),
    )


def live_plan_report(case: str, published: list,
                     limit_rad_s: float = REFERENCE_VELOCITY_ABORT_RAD_S) -> dict:
    """Every trajectory an executed case will actually execute, end to end.

    `published` is an ordered list of `(label, candidate, include_jitter)`
    triples supplied by the caller, because only the caller knows what the
    filter accepted. "Published" is shorthand: the F1 fallback is not a new
    publication but the continuation of a trajectory the controller already
    holds, and it is checked here for exactly that reason -- it is motion
    that will happen. For a corrected executed case the list is, in
    order: the prepositioning transition from rest at P0; chunk 0 from the
    ACTUAL posture the robot holds when it is adopted; every replacement
    chunk from the preceding chunk's reference state at the replacement
    instant and across the adoption-jitter grid; and, where a fallback is
    selected, the validated fallback trajectory from the reference state at
    the rejection instant. A REJECTED candidate is never published and is
    therefore never listed here.

    Returns the per-trajectory reports and an overall decision. It does not
    publish, launch or measure anything.
    """
    if not published:
        raise ValueError(f"{case}: no trajectory to check dynamically")
    entries = [candidate_velocity_bound(candidate, label=label,
                                        include_jitter=include_jitter)
               for label, candidate, include_jitter in published]
    decisions = [feasibility(entry, limit_rad_s) for entry in entries]
    worst = max(range(len(decisions)),
                key=lambda i: decisions[i]["max_abs_vel_rad_s"])
    return dict(
        case=case, limit_rad_s=float(limit_rad_s),
        trajectories=entries, decisions=decisions,
        feasible=all(d["feasible"] for d in decisions),
        worst=decisions[worst],
        infeasible_labels=[d["label"] for d in decisions if not d["feasible"]],
    )


def assert_live_plan_feasible(report: dict) -> dict:
    """Refuse to publish a dynamically infeasible plan. Raises, so a caller
    cannot proceed by ignoring a return value."""
    if report["feasible"]:
        return report
    worst = report["worst"]
    raise RuntimeError(
        f"DYNAMIC INFEASIBILITY, nothing published: {report['case']} predicts a "
        f"controller-interpolated reference velocity of "
        f"{worst['max_abs_vel_rad_s']:.6f} rad/s on {worst['max_abs_vel_joint']} "
        f"in segment {worst['max_abs_vel_segment']} of {worst['label']}, at or "
        f"above the inherited {worst['limit_rad_s']} rad/s abort threshold "
        f"(infeasible: {', '.join(report['infeasible_labels'])})")
