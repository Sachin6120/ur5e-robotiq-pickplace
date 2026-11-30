#!/usr/bin/env python3
"""CS3 — virtual safety-zone enforcement: the geometric filter and fallback.

NAMING. This is **CS3** (virtual keep-out zones), not the historical
**CS0.3** controller-seam qualification (`cs03_*`).

WHAT THIS MODULE DECIDES
    Given a candidate action chunk -- a `trajectory_msgs/JointTrajectory`-shaped
    set of waypoints with positions and velocities -- and the controller
    reference state it would be adopted from, decide ACCEPT or REJECT against
    one declared axis-aligned keep-out box, and on REJECT select a validated
    fallback that reaches rest.

WHAT IT DOES NOT CLAIM
    * It is NOT a certified protective stop. It is a software pre-publication
      filter in a simulated experiment: no safety rating, no independent
      channel, no fault detection, no guaranteed reaction time. Rejecting a
      command does not stop what the controller is already executing; the
      fallback addresses that, and only as far as the fallback is validated.
    * It is NOT a collision checker. It answers one question -- does the robot
      enter the declared box -- using conservative enclosures. The table, the
      object, self-collision and every other body are out of scope.
    * It is NOT qualified for high-rate streaming. CS0.4 streaming remains
      FAIL / LIVE. CS3 uses the qualified CS0.3 / CS12R low-rate trajectory
      replacement pathway and nothing else.

THE CONTROLLER INTERPOLATION MODEL THIS FILTER EVALUATES
    `JointTrajectoryController` 4.40.1 interpolates between consecutive
    trajectory points with a cubic Hermite spline on the commanded positions
    and velocities, and on adoption blends from its CURRENT reference position
    and velocity to the new trajectory's first point. CS3 therefore evaluates,
    at `SAMPLE_DT_S`:
      1. the adoption blend, from each reference state in the declared
         adoption-jitter window to the chunk's first waypoint;
      2. every inter-waypoint cubic Hermite segment of the chunk body.
    Waypoint-only or endpoint-only checking is explicitly insufficient, and
    the offline tests prove it on case Z2.

WHY SAMPLING IS STILL SOUND
    Sampling alone could step over a thin violation. CS3 does not rely on the
    samples: between two consecutive samples it subtracts a rigorous Lipschitz
    bound on how far any enclosed point can move
    (`cs3_geometry.RobotModel.motion_bound_m`). The reported certified
    clearance is a lower bound on the TRUE continuous-time clearance of the
    commanded path, not merely the smallest sampled value.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import CubicHermiteSpline

import cs03_common as C
import cs12_smoothing as S
import cs3_geometry as G

# --------------------------------------------------------------------------
# Frozen CS3 numeric declarations. Mirrored in
# docs/chunk_safety/CS03_ZONES_CONTRACT.md; change both or neither.
# --------------------------------------------------------------------------

#: The single configurable keep-out box, in the robot base frame. "Configurable"
#: means the filter accepts any `KeepOutZone`; this is the frozen campaign one.
CS3_ZONE = G.KeepOutZone(
    name="CS3_ZONE_A",
    lower=(0.40, -0.18, 0.54),
    upper=(0.62, 0.02, 0.76),
    frame=G.BASE_FRAME,
)

#: Trajectory sampling resolution, seconds. One controller period at 500 Hz,
#: so the filter samples the interpolation at the rate the controller
#: evaluates it. Resolution is a tightness/cost choice, never a soundness one:
#: the per-interval Lipschitz bound is what makes the result certified.
SAMPLE_DT_S = 1.0 / C.CONTROLLER_UPDATE_RATE_HZ

#: Required certified clearance, metres. A candidate is accepted only when its
#: certified clearance strictly EXCEEDS this. Build-up (see the contract):
#:   tracking allowance  0.0100 rad/joint x sum(R_j) = 4.181350 -> 0.041814 m
#:   model / numerical allowance                                -> 0.005000 m
#:                                                         total   0.046814 m
#: rounded up to 0.050000 m. Inter-sample motion is NOT folded in here: it is
#: subtracted exactly, per interval, by the Lipschitz bound.
CLEARANCE_MARGIN_M = 0.050

#: Per-joint tracking-error allowance behind the margin above. 1.69x the worst
#: measured-versus-reference position error in the qualified CS12R campaign
#: (0.005912 rad, run M1_rep3, wrist_3_joint, re-derived here over all 15 runs
#: and 56276 applicable samples) and half the 0.02 rad CS0.4 admissibility
#: bound. `cs3_analyze.tracking_check` verifies this assumption against every
#: applicable sample of every CS3 run and invalidates the clearance-bound
#: build-up for any run that exceeds it.
TRACKING_ALLOWANCE_RAD = 0.0100

#: Adoption instant uncertainty, seconds. header.stamp is zero under the CS0.3
#: pathway, so a chunk's time base begins at adoption and publication jitter
#: changes WHICH reference state the blend starts from, not the blend's
#: duration. The adoption blend is therefore evaluated from every reference
#: state the preceding trajectory occupies in [-J, +J] about the nominal
#: instant, at SAMPLE_DT_S. J is the frozen CS0.3 publication-jitter bound.
ADOPTION_JITTER_S = C.MAX_PUBLISH_JITTER_S

#: Candidates are evaluated only within this joint-space box around P0, per
#: joint. Outside it a candidate is rejected as out-of-domain, which is a
#: DIFFERENT reason from a zone violation and is recorded separately. It is
#: set wide enough that every predeclared unsafe case Z1/Z2/Z3 is rejected on
#: `zone_violation` and NOT on this envelope, so the zone is demonstrably the
#: binding criterion. It is not a publication envelope: the unchanged CS0.3
#: `assert_plan_within_envelope` guard is a separate, later gate that only
#: accepted trajectories ever reach.
EVAL_ENVELOPE_RAD = 2.0

#: Bounded fallback brake.
FALLBACK_BRAKE_S = 0.5
FALLBACK_BRAKE_SAMPLE_DT_S = 0.010
FALLBACK_MAX_ABS_ACC_RAD_S2 = 2.0

#: Reported per-candidate processing bound, seconds, used as an abort
#: threshold on the measured latency. CS3 pre-validates the WHOLE plan during
#: preparation, before the run starts, exactly as CS1/CS2 pre-builds its
#: splices; the stored decision is then applied at the publication instant.
#: CS3 therefore makes NO online real-time filtering claim and this bound is
#: not a control-loop deadline. The single-start-state decision cost -- the
#: online-equivalent figure -- is measured and reported separately against
#: `ONLINE_EQUIVALENT_REFERENCE_S`, again as a measurement and not a
#: qualification.
MAX_FILTER_S_PER_CANDIDATE = 3.0

#: The 1.0 s chunk period, recorded so the measured single-start-state
#: latency can be reported as a fraction of it. Reporting only; no gate.
ONLINE_EQUIVALENT_REFERENCE_S = C.CHUNK_PERIOD_S

N = len(C.ARM_JOINTS)

REASON_ZONE = "zone_violation"
REASON_MALFORMED = "malformed_candidate"
REASON_NONFINITE = "nonfinite_candidate"
REASON_ENVELOPE = "outside_evaluation_envelope"
REASON_LIMITS = "joint_limit_violation"


# --------------------------------------------------------------------------
# Candidate representation
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class StartState:
    """A controller reference state a candidate could be adopted from."""

    positions: tuple
    velocities: tuple

    @staticmethod
    def at_rest(positions) -> "StartState":
        return StartState(tuple(float(v) for v in positions), (0.0,) * N)

    def as_dict(self) -> dict:
        return dict(positions=list(self.positions), velocities=list(self.velocities))


@dataclass
class Candidate:
    """A synthetic policy action chunk, exactly as it would be published.

    `start` is the nominal adoption reference state. `jitter_starts` are the
    additional reference states the preceding trajectory occupies inside the
    declared adoption-jitter window; the filter evaluates the adoption blend
    from every one of them. A candidate adopted from rest has none.
    """

    case: str
    index: int
    start: StartState
    waypoints: list                   # list[C.ChunkPoint]
    description: str = ""
    jitter_starts: tuple = ()

    def start_states(self) -> tuple:
        seen = [self.start]
        for state in self.jitter_starts:
            if state not in seen:
                seen.append(state)
        return tuple(seen)

    def as_dict(self) -> dict:
        return dict(case=self.case, index=self.index, description=self.description,
                    start=self.start.as_dict(),
                    jitter_start_count=len(self.jitter_starts),
                    waypoints=[dict(time_from_start_s=p.time_from_start_s,
                                    positions=list(p.positions),
                                    velocities=list(p.velocities))
                               for p in self.waypoints])


def candidate_from_chunk(case: str, chunk, start: StartState,
                         description: str = "", jitter_starts=()) -> Candidate:
    return Candidate(case=case, index=chunk.index, start=start,
                     waypoints=list(chunk.points),
                     description=description or chunk.condition,
                     jitter_starts=tuple(jitter_starts))


# --------------------------------------------------------------------------
# Structural validation: malformed and nonfinite rejection
# --------------------------------------------------------------------------

def _nonfinite(values) -> bool:
    try:
        return not all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError):
        return True


def structural_reasons(candidate: Candidate) -> tuple[list, list]:
    """Reject malformed or nonfinite candidates before any geometry runs.

    `REASON_NONFINITE` is reported separately from `REASON_MALFORMED` so the
    evidence distinguishes "NaN or inf arrived" from "shape or ordering wrong".
    """
    reasons: set = set()
    detail: list = []
    for label, state in [("nominal", candidate.start)] + \
            [(f"jitter[{i}]", s) for i, s in enumerate(candidate.jitter_starts)]:
        if _nonfinite(state.positions) or _nonfinite(state.velocities):
            reasons.add(REASON_NONFINITE)
            detail.append(f"{label} start state is not finite")
        if len(state.positions) != N or len(state.velocities) != N:
            reasons.add(REASON_MALFORMED)
            detail.append(f"{label} start state is not six positions "
                          f"and six velocities")
    if not candidate.waypoints:
        reasons.add(REASON_MALFORMED)
        detail.append("candidate has no waypoints")
    previous = 0.0
    for order, point in enumerate(candidate.waypoints):
        if len(point.positions) != N or len(point.velocities) != N:
            reasons.add(REASON_MALFORMED)
            detail.append(f"waypoint {order} is not six positions and six velocities")
            continue
        if _nonfinite(point.positions) or _nonfinite(point.velocities) or \
                not math.isfinite(point.time_from_start_s):
            reasons.add(REASON_NONFINITE)
            detail.append(f"waypoint {order} is not finite")
            continue
        if point.time_from_start_s <= previous:
            reasons.add(REASON_MALFORMED)
            detail.append(f"waypoint {order} time {point.time_from_start_s} does "
                          f"not increase past {previous}")
        previous = point.time_from_start_s
    last = candidate.waypoints[-1] if candidate.waypoints else None
    if last is not None and len(last.velocities) == N and not _nonfinite(last.velocities):
        if any(abs(float(v)) > 1e-12 for v in last.velocities):
            reasons.add(REASON_MALFORMED)
            detail.append("final waypoint velocity is non-zero; the controller's "
                          "validate_trajectory_msg would reject the message")
    ordered = [r for r in (REASON_NONFINITE, REASON_MALFORMED) if r in reasons]
    return ordered, detail


def envelope_reasons(samples: np.ndarray, p0) -> tuple[list, list]:
    """Domain and joint-limit checks on the sampled interpolation."""
    reasons: list = []
    detail: list = []
    if samples.size == 0:
        return reasons, detail
    deviation = np.max(np.abs(samples - np.asarray(p0, float)), axis=0)
    for index, value in enumerate(deviation):
        if value > EVAL_ENVELOPE_RAD:
            reasons.append(REASON_ENVELOPE)
            detail.append(f"{C.ARM_JOINTS[index]} deviates {value:.6f} rad from P0, "
                          f"outside the {EVAL_ENVELOPE_RAD} rad CS3 evaluation "
                          f"envelope")
    worst = float(np.max(np.abs(samples)))
    if worst > C.LIMIT_POS_RAD:
        reasons.append(REASON_LIMITS)
        detail.append(f"interpolated position {worst:.6f} rad exceeds the robot's "
                      f"+-2pi joint limit")
    return sorted(set(reasons)), detail


# --------------------------------------------------------------------------
# Controller interpolation
# --------------------------------------------------------------------------

#: Largest absolute value on [0,1] of the cubic Hermite basis functions that
#: carry the endpoint DERIVATIVES, h10(s) = s(1-s)^2 and h11(s) = s^2(s-1):
#: both peak at 4/27 ~ 0.148148. Used by `interval_motion_bound` to cover
#: interior extrema of the interpolant -- see its docstring.
HERMITE_DERIVATIVE_BASIS_MAX = 4.0 / 27.0


def _hermite_samples(t0: float, t1: float, q0, v0, q1, v1,
                     dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sample one controller cubic Hermite segment, endpoints included.

    Returns times, positions AND the interpolant's own velocities. The
    velocities are not cosmetic: `interval_motion_bound` needs the endpoint
    derivatives of each sampling interval to cover interior extrema.
    """
    if not (math.isfinite(t0) and math.isfinite(t1)) or t1 <= t0:
        raise ValueError("interpolation segment must have increasing finite times")
    spline = CubicHermiteSpline(
        [t0, t1],
        np.stack((np.asarray(q0, float), np.asarray(q1, float))),
        np.stack((np.asarray(v0, float), np.asarray(v1, float))), axis=0)
    count = max(2, int(math.ceil((t1 - t0) / dt)) + 1)
    grid = np.linspace(t0, t1, count)
    return (grid, np.asarray(spline(grid), float),
            np.asarray(spline(grid, 1), float))


def adoption_blend_samples(candidate: Candidate, start: StartState,
                           dt: float = SAMPLE_DT_S
                           ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The controller's blend from `start` to the chunk's first waypoint."""
    first = candidate.waypoints[0]
    return _hermite_samples(0.0, first.time_from_start_s, start.positions,
                            start.velocities, first.positions, first.velocities, dt)


def chunk_body_samples(candidate: Candidate, dt: float = SAMPLE_DT_S
                       ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The chunk's own inter-waypoint segments. Independent of the adoption
    instant, so it is evaluated once however many start states are checked."""
    points = candidate.waypoints
    times = [np.asarray([points[0].time_from_start_s], float)]
    samples = [np.asarray([points[0].positions], float)]
    speeds = [np.asarray([points[0].velocities], float)]
    for left, right in zip(points, points[1:]):
        segment_times, segment_samples, segment_speeds = _hermite_samples(
            left.time_from_start_s, right.time_from_start_s, left.positions,
            left.velocities, right.positions, right.velocities, dt)
        times.append(segment_times[1:])
        samples.append(segment_samples[1:])
        speeds.append(segment_speeds[1:])
    return np.concatenate(times), np.vstack(samples), np.vstack(speeds)


def interpolate_candidate(candidate: Candidate, start: StartState | None = None,
                          dt: float = SAMPLE_DT_S
                          ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The complete commanded path: adoption blend followed by the chunk body.

    The blend's last sample and the body's first sample are the same waypoint,
    so the two are joined without duplication and without a gap. At that
    shared waypoint both segments' Hermite derivative equals the waypoint's
    commanded velocity, so the joined velocity series is continuous there.
    """
    blend_times, blend_samples, blend_speeds = adoption_blend_samples(
        candidate, start or candidate.start, dt)
    body_times, body_samples, body_speeds = chunk_body_samples(candidate, dt)
    return (np.concatenate([blend_times, body_times[1:]]),
            np.vstack([blend_samples, body_samples[1:]]),
            np.vstack([blend_speeds, body_speeds[1:]]))


def interval_motion_bound(model: G.RobotModel, q0, q1, v0, v1,
                          h: float) -> float:
    """Bound the Cartesian excursion of ANY enclosed point over one interval.

    NET ENDPOINT DISPLACEMENT ALONE IS NOT ENOUGH. A joint can reverse inside
    a sampling interval -- the interpolant is a cubic, so its derivative is a
    quadratic and may change sign within the interval -- and then |q1 - q0|
    under-states how far the joint actually travelled. Demonstrated: a 2 ms
    interval with endpoint velocities +2.0 and -2.0 rad/s and equal endpoint
    positions has zero net displacement and a true enclosure excursion of
    9.24e-4 m, which `RobotModel.motion_bound_m` alone reports as 0.

    In Hermite form on s = (t - t0)/h,
        q(s) - q0 = h01(s)(q1 - q0) + h10(s) h v0 + h11(s) h v1
    with h01(s) = 3s^2 - 2s^3 in [0, 1] and
    |h10|, |h11| <= 4/27 on [0, 1]. Hence per joint
        max |q_j(t) - q_j(t0)| <= |q1_j - q0_j| + (4/27) h (|v0_j| + |v1_j|)
    and the Cartesian excursion of any enclosed point is at most
    sum_j R_j times that, by the same per-joint reach argument that
    `RobotModel.motion_bound_m` rests on. The bound is exact in form and
    conservative in value; it is checked against randomised interpolants and
    against an explicit reversal in `cs3_selftest.py`.
    """
    if not math.isfinite(h) or h <= 0.0:
        raise ValueError("interval duration must be finite and positive")
    a, b = np.asarray(q0, float), np.asarray(q1, float)
    da, db = np.asarray(v0, float), np.asarray(v1, float)
    for vector in (a, b, da, db):
        if vector.shape != (N,) or not np.isfinite(vector).all():
            raise ValueError("interval bound needs finite six-value states")
    reach = model.joint_reach_bound_m
    return float(sum(
        reach[joint] * (abs(b[index] - a[index])
                        + HERMITE_DERIVATIVE_BASIS_MAX * h
                        * (abs(da[index]) + abs(db[index])))
        for index, joint in enumerate(C.ARM_JOINTS)))


# --------------------------------------------------------------------------
# Certified clearance of a sampled path
# --------------------------------------------------------------------------

@dataclass
class PathClearance:
    """Certified clearance of one sampled commanded path."""

    certified_clearance_m: float
    min_sampled_clearance_m: float
    worst_time_s: float
    worst_link: str
    worst_witness: tuple
    worst_motion_bound_m: float
    sampled_penetration_depth_m: float
    samples: int
    per_link_min_m: dict = field(default_factory=dict)

    def as_dict(self) -> dict:
        return dict(certified_clearance_m=self.certified_clearance_m,
                    min_sampled_clearance_m=self.min_sampled_clearance_m,
                    worst_time_s=self.worst_time_s, worst_link=self.worst_link,
                    worst_witness_base_frame=list(self.worst_witness),
                    worst_interval_motion_bound_m=self.worst_motion_bound_m,
                    sampled_penetration_depth_m=self.sampled_penetration_depth_m,
                    samples=self.samples,
                    per_link_min_clearance_m=self.per_link_min_m)

    @staticmethod
    def worse(left: "PathClearance | None",
              right: "PathClearance | None") -> "PathClearance | None":
        """The more binding of two path clearances, merging per-link minima."""
        if left is None:
            return right
        if right is None:
            return left
        keep, other = ((left, right)
                       if left.certified_clearance_m <= right.certified_clearance_m
                       else (right, left))
        merged = dict(keep.per_link_min_m)
        for link, value in other.per_link_min_m.items():
            merged[link] = min(merged.get(link, math.inf), value)
        return PathClearance(
            certified_clearance_m=keep.certified_clearance_m,
            min_sampled_clearance_m=min(left.min_sampled_clearance_m,
                                        right.min_sampled_clearance_m),
            worst_time_s=keep.worst_time_s, worst_link=keep.worst_link,
            worst_witness=keep.worst_witness,
            worst_motion_bound_m=keep.worst_motion_bound_m,
            sampled_penetration_depth_m=max(left.sampled_penetration_depth_m,
                                            right.sampled_penetration_depth_m),
            samples=left.samples + right.samples, per_link_min_m=merged)


def path_clearance(model: G.RobotModel, times: np.ndarray, samples: np.ndarray,
                   speeds: np.ndarray, zone: G.KeepOutZone,
                   cache: dict | None = None) -> PathClearance:
    """Lower bound on the TRUE continuous-time clearance of a sampled path.

    Clearance is 1-Lipschitz in the Cartesian displacement of the enclosures,
    so for any t inside [t_i, t_{i+1}]
        clearance(t) >= min(clearance(t_i), clearance(t_{i+1})) - bound(i, i+1)
    where `bound` is `interval_motion_bound`, which covers interior extrema
    and direction reversals of the cubic interpolant and NOT merely the net
    endpoint displacement. The minimum of that expression over every interval
    is the certified clearance; with a single sample it degenerates to that
    sample's clearance.

    This is continuous in TRAJECTORY time. It is not continuous in ADOPTION
    time: see `evaluate` and the contract's section 5.2 for exactly what the
    adoption-instant grid does and does not certify.
    """
    if len(samples) != len(times) or len(samples) < 1:
        raise ValueError("times and samples must be non-empty and the same length")
    if len(speeds) != len(samples):
        raise ValueError("velocities must accompany every sample")
    if cache is None:
        per_sample = [G.configuration_clearance(model, row, zone) for row in samples]
    else:
        per_sample = []
        for row in samples:
            key = np.asarray(row, dtype=np.float64).tobytes()
            clearance = cache.get(key)
            if clearance is None:
                clearance = G.configuration_clearance(model, row, zone)
                cache[key] = clearance
            per_sample.append(clearance)
    sampled = [c.clearance_m for c in per_sample]
    worst_index = int(np.argmin(sampled))
    per_link: dict = {}
    for clearance in per_sample:
        for link, value in clearance.per_link_m.items():
            per_link[link] = min(per_link.get(link, math.inf), value)
    certified = float(sampled[worst_index])
    worst_bound = 0.0
    for index in range(len(samples) - 1):
        bound = interval_motion_bound(
            model, samples[index], samples[index + 1],
            speeds[index], speeds[index + 1],
            float(times[index + 1] - times[index]))
        interval = min(sampled[index], sampled[index + 1]) - bound
        if interval < certified:
            certified, worst_bound = float(interval), float(bound)
    worst = per_sample[worst_index]
    return PathClearance(
        certified_clearance_m=certified,
        min_sampled_clearance_m=float(sampled[worst_index]),
        worst_time_s=float(times[worst_index]), worst_link=worst.link,
        worst_witness=worst.witness, worst_motion_bound_m=worst_bound,
        sampled_penetration_depth_m=float(max(c.penetration_depth_m
                                              for c in per_sample)),
        samples=int(len(samples)),
        per_link_min_m={k: float(v) for k, v in per_link.items()})


# --------------------------------------------------------------------------
# The filter decision
# --------------------------------------------------------------------------

@dataclass
class Decision:
    accepted: bool
    reasons: list
    detail: list
    clearance: PathClearance | None
    start_states_evaluated: int
    processing_latency_s: float
    zone: dict
    candidate: dict
    geometry_evaluations: int = 0
    cache_hits: int = 0

    def as_dict(self) -> dict:
        return dict(accepted=self.accepted, reasons=list(self.reasons),
                    detail=list(self.detail),
                    clearance=self.clearance.as_dict() if self.clearance else None,
                    start_states_evaluated=self.start_states_evaluated,
                    processing_latency_s=self.processing_latency_s,
                    margin_required_m=CLEARANCE_MARGIN_M, sample_dt_s=SAMPLE_DT_S,
                    adoption_jitter_s=ADOPTION_JITTER_S,
                    zone=self.zone, candidate=self.candidate)


def evaluate(candidate: Candidate, zone: G.KeepOutZone = CS3_ZONE,
             model: G.RobotModel | None = None, p0=None,
             dt: float = SAMPLE_DT_S, *, memoize: bool = True) -> Decision:
    """ACCEPT or REJECT one candidate. Deterministic for identical input.

    Accepted only if the candidate is structurally sound, inside the CS3
    evaluation envelope, and its certified clearance strictly exceeds
    `CLEARANCE_MARGIN_M` for the chunk body AND for the adoption blend from
    every evaluated reference state.
    """
    started = time.perf_counter()
    model = model or G.load_model()
    p0 = list(C.load_p0()) if p0 is None else list(p0)
    reasons, detail = structural_reasons(candidate)
    if reasons:
        return Decision(False, reasons, detail, None, 0,
                        time.perf_counter() - started, zone.as_dict(),
                        candidate.as_dict())
    worst: PathClearance | None = None
    clearance_cache = {} if memoize else None
    evaluated = 0
    body_times, body_samples, body_speeds = chunk_body_samples(candidate, dt)
    for start in candidate.start_states():
        blend_times, blend_samples, blend_speeds = adoption_blend_samples(
            candidate, start, dt)
        first = evaluated == 0
        times = (np.concatenate([blend_times, body_times[1:]]) if first
                 else blend_times)
        samples = (np.vstack([blend_samples, body_samples[1:]]) if first
                   else blend_samples)
        speeds = (np.vstack([blend_speeds, body_speeds[1:]]) if first
                  else blend_speeds)
        envelope, envelope_detail = envelope_reasons(samples, p0)
        evaluated += 1
        if envelope:
            reasons.extend(envelope)
            detail.extend(envelope_detail)
            break
        worst = PathClearance.worse(worst, path_clearance(model, times, samples,
                                                          speeds, zone, clearance_cache))
    if not reasons and worst is not None and \
            worst.certified_clearance_m <= CLEARANCE_MARGIN_M:
        reasons.append(REASON_ZONE)
        detail.append(
            f"certified clearance {worst.certified_clearance_m:.6f} m does not "
            f"exceed the required {CLEARANCE_MARGIN_M:.6f} m; limiting link "
            f"{worst.worst_link} at t={worst.worst_time_s:.4f} s")
    reasons = sorted(set(reasons))
    return Decision(accepted=not reasons, reasons=reasons, detail=detail,
                    clearance=worst, start_states_evaluated=evaluated,
                    processing_latency_s=time.perf_counter() - started,
                    zone=zone.as_dict(), candidate=candidate.as_dict(),
                    geometry_evaluations=(len(clearance_cache) if memoize else
                                          (worst.samples if worst else 0)),
                    cache_hits=((worst.samples - len(clearance_cache)) if
                                memoize and worst else 0))


# --------------------------------------------------------------------------
# Fallback selection
# --------------------------------------------------------------------------

FALLBACK_ACTIVE_TAIL = "active_trajectory_tail"
FALLBACK_BOUNDED_BRAKE = "bounded_quintic_brake"
FALLBACK_NONE = "none_validated"


@dataclass
class Fallback:
    kind: str
    validated: bool
    reasons: list
    clearance: PathClearance | None
    trajectory: list                  # list[C.ChunkPoint]
    peak_abs_acc_rad_s2: float | None
    detail: list

    def as_dict(self) -> dict:
        return dict(kind=self.kind, validated=self.validated,
                    reasons=list(self.reasons), detail=list(self.detail),
                    clearance=self.clearance.as_dict() if self.clearance else None,
                    peak_abs_acc_rad_s2=self.peak_abs_acc_rad_s2,
                    trajectory=[dict(time_from_start_s=p.time_from_start_s,
                                     positions=list(p.positions),
                                     velocities=list(p.velocities))
                                for p in self.trajectory])


def reference_state_at(candidate: Candidate, t_s: float,
                       dt: float = SAMPLE_DT_S) -> StartState:
    """The commanded reference position and velocity of a candidate at `t_s`.

    Velocity comes from the same cubic Hermite the controller uses, evaluated
    as a one-sided finite difference of the sampled interpolation at `dt`, so
    it is consistent with what the filter checked rather than re-derived.
    """
    times, samples, _ = interpolate_candidate(candidate, candidate.start, dt)
    index = int(np.argmin(np.abs(times - t_s)))
    nxt = min(index + 1, len(samples) - 1)
    span = max(float(times[nxt] - times[index]), dt)
    velocity = (samples[nxt] - samples[index]) / span
    return StartState(tuple(float(v) for v in samples[index]),
                      tuple(float(v) for v in velocity))


def active_tail_candidate(case: str, active: Candidate,
                          rejection_time_s: float,
                          dt: float = SAMPLE_DT_S) -> Candidate:
    """The part of an already-adopted trajectory that is still ahead of it.

    REJECTION DOES NOT STOP MOTION. If a replacement is refused, the
    controller keeps executing whatever it already holds. Under the CS0.3
    pathway every chunk carries a mandatory zero-velocity stop tail, so the
    held trajectory does reach rest on its own -- but only if its remainder is
    itself clear of the zone, which is what this candidate exists to check.
    """
    remaining = [point for point in active.waypoints
                 if point.time_from_start_s > rejection_time_s + 1e-12]
    if not remaining:
        raise ValueError("the active trajectory has no remaining waypoints")
    shifted = [C.ChunkPoint(point.time_from_start_s - rejection_time_s,
                            list(point.positions), list(point.velocities))
               for point in remaining]
    return Candidate(case=case, index=active.index,
                     start=reference_state_at(active, rejection_time_s, dt),
                     waypoints=shifted,
                     description=f"remaining tail of {active.case} chunk "
                                 f"{active.index} from t={rejection_time_s:.3f} s")


def bounded_brake_candidate(case: str, start: StartState,
                            brake_s: float = FALLBACK_BRAKE_S) -> Candidate:
    """A bounded quintic deceleration from `start` to rest.

    Built with the already-validated CS1/CS2 quintic splice
    (`cs12_smoothing.quintic_splice`), which matches position, velocity and
    acceleration at both ends. The terminal state is rest with zero
    acceleration; the stopping displacement v0*T/2 is the quintic's own
    choice for that terminal condition and introduces no overshoot.
    """
    if not math.isfinite(brake_s) or brake_s <= 0.0:
        raise ValueError("brake duration must be finite and positive")
    q0 = np.asarray(start.positions, float)
    v0 = np.asarray(start.velocities, float)
    curve = S.quintic_splice(q0, v0, np.zeros(N), q0 + v0 * brake_s / 2.0,
                             np.zeros(N), np.zeros(N), brake_s)
    count = max(2, int(round(brake_s / FALLBACK_BRAKE_SAMPLE_DT_S)))
    points = []
    for step in range(1, count + 1):
        t = brake_s * step / count
        position, velocity, _ = curve.sample(float(t))
        points.append(C.ChunkPoint(t, position.tolist(), velocity.tolist()))
    points[-1].velocities = [0.0] * N
    return Candidate(case=case, index=-1, start=start, waypoints=points,
                     description="bounded quintic brake to rest")


def peak_abs_acceleration(candidate: Candidate, dt: float = SAMPLE_DT_S) -> float:
    """Peak |acceleration| of the interpolant, differentiated from its own
    Hermite velocities rather than twice from positions."""
    times, _, speeds = interpolate_candidate(candidate, candidate.start, dt)
    if len(times) < 3:
        return 0.0
    return float(np.max(np.abs(np.gradient(speeds, times, axis=0))))


def select_fallback(case: str, active: Candidate | None, rejection_time_s: float,
                    zone: G.KeepOutZone = CS3_ZONE,
                    model: G.RobotModel | None = None, p0=None,
                    evaluate_fn=None) -> Fallback:
    """Ordered, predeclared fallback selection. No search, no tuning.

    F1  the remaining tail of the already-adopted trajectory, which under the
        CS0.3 pathway terminates at rest; taken if its remainder is clear.
    F2  a bounded quintic brake to rest from the reference state at the
        rejection instant; taken if it is clear AND its peak |acceleration| is
        inside the declared bound.
    F3  nothing validated -- experimental execution must be PREVENTED and the
        limitation reported. The campaign refuses to launch in that state.
    """
    model = model or G.load_model()
    evaluate_fn = evaluate if evaluate_fn is None else evaluate_fn
    detail: list = []
    brake_start: StartState | None = None
    if active is not None:
        try:
            tail = active_tail_candidate(f"{case}_F1", active, rejection_time_s)
        except ValueError as exc:
            detail.append(f"F1 unavailable: {exc}")
        else:
            decision = evaluate_fn(tail, zone, model, p0)
            if decision.accepted:
                return Fallback(FALLBACK_ACTIVE_TAIL, True, [], decision.clearance,
                                tail.waypoints, None,
                                detail + ["F1 validated: the held trajectory's "
                                          "remainder is clear and ends at rest"])
            detail.append(f"F1 rejected: {sorted(decision.reasons)}")
            brake_start = tail.start
    if brake_start is None:
        detail.append("F2 unavailable: no reference state to brake from")
        return Fallback(FALLBACK_NONE, False, [REASON_MALFORMED], None, [], None,
                        detail + ["NO VALIDATED FALLBACK: experimental execution "
                                  "must be prevented and the limitation reported"])
    brake = bounded_brake_candidate(f"{case}_F2", brake_start)
    decision = evaluate_fn(brake, zone, model, p0)
    peak = peak_abs_acceleration(brake)
    if decision.accepted and peak <= FALLBACK_MAX_ABS_ACC_RAD_S2:
        return Fallback(FALLBACK_BOUNDED_BRAKE, True, [], decision.clearance,
                        brake.waypoints, peak,
                        detail + ["F2 validated: bounded brake reaches rest clear "
                                  "of the zone"])
    if not decision.accepted:
        detail.append(f"F2 rejected: {sorted(decision.reasons)}")
    if peak > FALLBACK_MAX_ABS_ACC_RAD_S2:
        detail.append(f"F2 rejected: peak |acceleration| {peak:.6f} rad/s^2 exceeds "
                      f"the declared {FALLBACK_MAX_ABS_ACC_RAD_S2} rad/s^2 bound")
    return Fallback(FALLBACK_NONE, False, sorted(decision.reasons) or [REASON_ZONE],
                    None, [], peak,
                    detail + ["NO VALIDATED FALLBACK: experimental execution must "
                              "be prevented and the limitation reported"])


# --------------------------------------------------------------------------
# Measured-state clearance, for the live monitor
# --------------------------------------------------------------------------

def measured_clearance(model: G.RobotModel, positions,
                       zone: G.KeepOutZone = CS3_ZONE) -> G.ConfigurationClearance:
    """Clearance of a MEASURED joint state, with NO margin applied.

    This is the actual-state measurement the live evaluation records, against
    which the predicted commanded-path clearance is compared. A measured
    clearance at or below zero is a recorded zone penetration.
    """
    return G.configuration_clearance(model, positions, zone)
