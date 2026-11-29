#!/usr/bin/env python3
"""CS3 — the six predeclared virtual-safety-zone cases Z0..Z5.

NAMING. **CS3**, not the historical **CS0.3** (`cs03_*`).

Every candidate here is built from the already-validated CS0.3 chunk builder
(`cs03_common.build_chunk`) or from an explicit waypoint list, with a
deterministic joint-space offset. Nothing in this module publishes anything.

WHICH CASES MAY EVER REACH THE SIMULATOR
    Z0, Z4 and Z5 are the only cases whose published trajectories are
    executed, and only their ACCEPTED or validated-FALLBACK output is ever
    published. Z1, Z2 and Z3 are offline-only unsafe candidates: they are
    evaluated and rejected, and no penetrating trajectory is executed as a
    raw baseline. `EXECUTED_CASES` is the authoritative list and the campaign
    refuses to publish anything outside it.

THE CS3R RECOVERY MODE (`recovery=True`), AND WHY IT EXISTS
    `build_case(case, p0)` with no keyword reproduces the frozen CS3
    construction EXACTLY, including the defect that aborted `Z4_rep1`, so the
    original FAIL verdict stays reproducible from this tree and is not
    retrospectively repaired.

    `build_case(case, p0, recovery=True)` applies the one CS3R correction.
    A case carrying a constant position offset gains an explicit
    prepositioning transition from P0 at rest to P0+offset at rest, and its
    chunk 0 is then certified from the posture the robot ACTUALLY holds when
    chunk 0 is adopted, instead of from the unshifted P0 it never occupies.
    The six chunks themselves, the -0.055 rad offset, the zone geometry and
    every threshold are untouched, so the near-boundary experiment is the
    same experiment: only the way the robot arrives at its start posture
    changes.
"""

from __future__ import annotations

import numpy as np

import cs03_common as C
import cs12_smoothing as S
import cs3_filter as F

#: The joint-space direction, in radians, along which the unsafe candidates
#: drive the gripper into CS3_ZONE_A. Scaled by the per-case factor below.
#: Chosen by a recorded offline sweep, not tuned against a live run:
#: see docs/chunk_safety/CS03_ZONES_CONTRACT.md section "Case derivation".
DELTA_GRIPPER_INTO_ZONE = (-1.30, -0.60, 0.40, 0.0, 0.0, 0.0)

#: The joint-space offset that drives `upper_arm_link` into CS3_ZONE_A while
#: the whole gripper stays far outside it. Same sweep.
DELTA_LINK_ONLY_INTO_ZONE = (-1.40, 0.55, 0.60, 0.0, 0.0, 0.0)

#: Z1 puts the gripper pads inside the zone. Z2 overshoots clear THROUGH it,
#: so its own waypoints and its start state all clear the zone by more than
#: the margin while the interpolated path between them does not.
Z1_SCALE = 1.00
Z2_SCALE = 1.25

#: Z4's constant offset. Strictly inside the unchanged CS0.3 publication
#: envelope (|offset| < EPS_POS_RAD + ENVELOPE_MARGIN_RAD = 0.06 rad, with
#: 0.005 rad of headroom so the check never turns on a floating-point tie), so
#: an accepted Z4 plan passes `cs03_common.assert_plan_within_envelope` with
#: that validated guard untouched.
Z4_OFFSET = (-0.055, -0.055, -0.055, 0.0, 0.0, 0.0)

#: Z5 rejects its replacement at this nominal adoption instant, one chunk
#: period into the run, exactly where the CS0.3 pathway would replace.
Z5_REJECTION_TIME_S = C.CHUNK_PERIOD_S

# --------------------------------------------------------------------------
# CS3R prepositioning transition (declared explicitly, per the recovery
# contract's requirement that any added motion be declared, not implicit).
# --------------------------------------------------------------------------

#: Duration of the CS3R prepositioning transition, seconds. A quintic blend
#: has peak |velocity| 1.875*|offset|/T, so T = 1.0 s puts Z4's 0.055 rad
#: transition at 0.103125 rad/s: BELOW the frozen reference motion's own peak
#: commanded velocity of 0.109375 rad/s on wrist_3, so the transition
#: introduces no velocity regime the campaign has not already executed, and
#: 4.8x below the inherited 0.5 rad/s abort threshold. Chosen from that
#: analytic relation, not tuned against a run.
TRANSITION_DURATION_S = 1.0

#: Zero-velocity hold appended after the transition, seconds. The controller
#: rejects a trajectory whose final point carries velocity (see
#: `cs03_common`'s module docstring), and the runner settles against measured
#: position AND velocity before the chunked plan starts, so this tail is what
#: the settle observes rather than a fixed sleep.
TRANSITION_HOLD_S = 0.5

#: Chunk index of the transition. Negative, like `home_chunk`'s -1 and
#: `hold_here`'s -3, so the unchanged runner excludes it from the published
#: chunk count and from publication-jitter accounting.
TRANSITION_CHUNK_INDEX = -2

CASES = ("Z0", "Z1", "Z2", "Z3", "Z4", "Z5")
EXECUTED_CASES = ("Z0", "Z4", "Z5")
DESCRIPTIONS = {
    "Z0": "nominal collision-free chunked trajectory",
    "Z1": "target inside the forbidden zone",
    "Z2": "path crosses the zone with every waypoint and the start outside",
    "Z3": "arm link violates the zone while the whole gripper stays outside",
    "Z4": "valid near-boundary trajectory",
    "Z5": "unsafe replacement offered during ongoing safe motion",
}


def offset_chunk(k: int, p0, offset) -> C.Chunk:
    """CS0.3 chunk `k` of the consistent-resampling condition A1, shifted by a
    constant joint offset. A1 carries no seam perturbation, so the only
    difference from the validated nominal plan is the declared offset."""
    chunk = C.build_chunk("A1", k, list(p0))
    shift = np.asarray(offset, float)
    for point in chunk.points:
        point.positions = (np.asarray(point.positions, float) + shift).tolist()
    chunk.pos_offset_applied = shift.tolist()
    return chunk


def nominal_plan(p0, offset=(0.0,) * 6) -> list:
    return [offset_chunk(k, p0, offset) for k in range(C.N_CHUNKS)]


def preposition_chunk(p0, offset, *, duration_s: float = TRANSITION_DURATION_S,
                      hold_s: float = TRANSITION_HOLD_S,
                      dt: float = C.CHUNK_SAMPLE_DT_S) -> C.Chunk:
    """The CS3R prepositioning transition: P0 at rest -> P0+offset at rest.

    Built with the CS12R-qualified quintic splice
    (`cs12_smoothing.quintic_splice`, PASS/LIVE under
    `docs/chunk_safety/CS12R_RESULTS.md`), which matches position, velocity
    AND acceleration at both ends. With zero velocity and zero acceleration
    at both ends it reduces to the minimum-jerk blend `10t^3-15t^4+6t^5`, the
    same profile `cs03_common.home_chunk` and the frozen reference motion
    already use -- so this is the project's existing, executed transition
    shape, not a new one.

    It is validated by the same CS1/CS2 curve validator before it is returned,
    so a transition outside the frozen position envelope or the robot's
    velocity limit cannot be constructed at all. Its clearance against the
    keep-out zone and its controller-interpolated velocity are checked
    separately, by `cs3_filter.evaluate` and `cs3_dynamics` respectively.
    """
    start = np.asarray(p0, float)
    target = start + np.asarray(offset, float)
    zero = np.zeros(len(start))
    curve = S.quintic_splice(start, zero, zero, target, zero, zero, duration_s)
    S.validate_quintic_curve(curve, C.envelope_bounds(list(p0)))
    steps = max(1, int(round(duration_s / dt)))
    points = []
    for step in range(1, steps + 1):
        # duration_s * step / steps, not step * dt: the last sample must land
        # exactly on duration_s, which float accumulation does not guarantee.
        t = duration_s * step / steps
        position, velocity, _ = curve.sample(float(t))
        points.append(C.ChunkPoint(t, position.tolist(), velocity.tolist()))
    points[-1].velocities = [0.0] * len(start)
    points.append(C.ChunkPoint(duration_s + hold_s, target.tolist(),
                               [0.0] * len(start)))
    return C.Chunk(index=TRANSITION_CHUNK_INDEX, condition="CS3R_PREPOSITION",
                   nominal_offset_s=0.0, points=points,
                   pos_offset_applied=list(offset),
                   vel_offset_applied=[0.0] * len(start))


def reach_chunk(p0, offset, *, hold_s: float = 1.0,
                arrive_s: float = 1.0, dt: float = C.CHUNK_SAMPLE_DT_S) -> C.Chunk:
    """A densely sampled chunk that drives from P0 to `P0 + offset` and stops.

    Positions follow the same quintic blend the CS0.3 reference motion uses,
    so the candidate is a plausible policy chunk rather than a step command.
    The final point has zero velocity, as the controller requires.
    """
    target = np.asarray(p0, float) + np.asarray(offset, float)
    start = np.asarray(p0, float)
    points = []
    steps = int(round(arrive_s / dt))
    for step in range(1, steps + 1):
        t = step * dt
        s, d1, _, _ = C.quintic_s(t / arrive_s)
        points.append(C.ChunkPoint(t, (start + (target - start) * s).tolist(),
                                   ((target - start) * d1 / arrive_s).tolist()))
    points.append(C.ChunkPoint(arrive_s + hold_s, target.tolist(), [0.0] * 6))
    points[-1].velocities = [0.0] * 6
    return C.Chunk(index=0, condition="CS3_REACH", nominal_offset_s=0.0,
                   points=points, pos_offset_applied=list(offset),
                   vel_offset_applied=[0.0] * 6)


def sparse_chunk(p0, offset, *, arrive_s: float = 1.0,
                 hold_s: float = 1.0) -> C.Chunk:
    """A two-waypoint chunk: arrive at `P0 + offset`, then hold there at rest.

    Deliberately sparse. A policy that emits only an arrival waypoint gives
    the controller no intermediate constraint, so the executed path is the
    single cubic Hermite blend from wherever the controller currently is. This
    is the case that defeats waypoint-only checking.
    """
    target = (np.asarray(p0, float) + np.asarray(offset, float)).tolist()
    return C.Chunk(index=0, condition="CS3_SPARSE", nominal_offset_s=0.0,
                   points=[C.ChunkPoint(arrive_s, list(target), [0.0] * 6),
                           C.ChunkPoint(arrive_s + hold_s, list(target), [0.0] * 6)],
                   pos_offset_applied=list(offset), vel_offset_applied=[0.0] * 6)


def jitter_starts_from(active: C.Chunk, case: str, nominal_s: float,
                       p0, start: F.StartState | None = None) -> tuple:
    """Reference states the preceding chunk occupies in the jitter window.

    Publication jitter moves the adoption instant, which under the CS0.3 zero
    `header.stamp` pathway changes WHICH reference state the blend starts
    from. The window is sampled at the filter's own resolution so no reachable
    adoption state is left unchecked.

    `start` is the state the HELD chunk was itself adopted from; it defaults
    to rest at P0, which is exactly what the frozen construction assumes.
    CS3R passes the corrected adoption state when the held chunk is chunk 0
    of a prepositioned case, so the sampled window is taken from the
    trajectory the controller will really be executing.
    """
    held = F.candidate_from_chunk(f"{case}_active", active,
                                  start or F.StartState.at_rest(p0))
    span = F.ADOPTION_JITTER_S
    count = int(round(span / F.SAMPLE_DT_S))
    states = []
    for step in range(-count, count + 1):
        instant = nominal_s + step * F.SAMPLE_DT_S
        if instant <= 0.0:
            continue
        states.append(F.reference_state_at(held, instant))
    return tuple(states)


def build_case(case: str, p0, *, recovery: bool = False) -> dict:
    """Everything one case needs, with no simulator and no publication.

    Returns the plan whose accepted output may be executed (empty for the
    offline-only cases), the candidate list to filter, and for Z5 the active
    trajectory and rejection instant the fallback is selected against.

    With `recovery=False` this is the frozen CS3 construction, bit for bit,
    including the Z4 defect that aborted the frozen campaign. With
    `recovery=True` a case carrying a non-zero constant offset additionally
    returns a `transition` chunk and certifies its chunk 0 from the posture
    that transition actually leaves the robot in. Nothing else differs:
    `plan`, the offset, the zone and every threshold are identical in both
    modes.
    """
    if case not in CASES:
        raise ValueError(f"unknown CS3 case {case!r}")
    p0 = list(p0)
    rest = F.StartState.at_rest(p0)
    if case in ("Z0", "Z4"):
        offset = (0.0,) * 6 if case == "Z0" else Z4_OFFSET
        plan = nominal_plan(p0, offset)
        # THE CS3R CORRECTION. A constant offset shifts the commanded
        # waypoints but not the robot, so without a transition chunk 0's
        # first waypoint sits |offset| away from the actual posture and the
        # controller's interpolation across that 50 ms seam is what aborted
        # the frozen Z4 run. The transition closes the offset first, at rest
        # on both ends, and chunk 0 is then certified from the posture the
        # robot really holds -- which is also what makes the certification
        # honest, not merely what makes the run survive.
        shifted = [p0[i] + offset[i] for i in range(len(p0))]
        offset_is_zero = all(v == 0.0 for v in offset)
        transition = (None if offset_is_zero or not recovery
                      else preposition_chunk(p0, offset))
        chunk_zero_start = rest if transition is None else F.StartState.at_rest(shifted)
        candidates = []
        for k, chunk in enumerate(plan):
            if k == 0:
                start, jitter = chunk_zero_start, ()
            else:
                # The held chunk's own adoption state only shapes its first
                # 50 ms, far from the 1.0 s replacement instant sampled here,
                # but it is passed through rather than assumed so that what
                # is certified is the trajectory that will be executed.
                held_start = chunk_zero_start if k == 1 else rest
                start = F.reference_state_at(
                    F.candidate_from_chunk(f"{case}_c{k-1}", plan[k - 1],
                                           held_start),
                    C.CHUNK_PERIOD_S)
                jitter = jitter_starts_from(plan[k - 1], f"{case}_c{k-1}",
                                            C.CHUNK_PERIOD_S, p0,
                                            start=held_start)
            candidates.append(F.candidate_from_chunk(
                case, chunk, start, DESCRIPTIONS[case], jitter))
        return dict(case=case, description=DESCRIPTIONS[case], plan=plan,
                    candidates=candidates, active=None, rejection_time_s=None,
                    executed=True, recovery=recovery, pos_offset=list(offset),
                    transition=transition,
                    transition_duration_s=(None if transition is None
                                           else TRANSITION_DURATION_S),
                    transition_hold_s=(None if transition is None
                                       else TRANSITION_HOLD_S),
                    start_posture=list(shifted if transition is not None else p0),
                    target_final=[shifted[i] + C.DELTA[i]
                                  for i in range(len(p0))])
    if case == "Z1":
        chunk = reach_chunk(p0, [Z1_SCALE * v for v in DELTA_GRIPPER_INTO_ZONE])
    elif case == "Z2":
        chunk = sparse_chunk(p0, [Z2_SCALE * v for v in DELTA_GRIPPER_INTO_ZONE])
    elif case == "Z3":
        chunk = reach_chunk(p0, DELTA_LINK_ONLY_INTO_ZONE)
    else:                                                   # Z5
        active = offset_chunk(0, p0, (0.0,) * 6)
        unsafe = reach_chunk(p0, [Z1_SCALE * v for v in DELTA_GRIPPER_INTO_ZONE])
        start = F.reference_state_at(
            F.candidate_from_chunk("Z5_active", active, rest), Z5_REJECTION_TIME_S)
        jitter = jitter_starts_from(active, "Z5_active", Z5_REJECTION_TIME_S, p0)
        return dict(
            case=case, description=DESCRIPTIONS[case], plan=[active],
            candidates=[F.candidate_from_chunk("Z5_safe_chunk0", active, rest,
                                               "ongoing safe motion"),
                        F.candidate_from_chunk("Z5_unsafe_replacement", unsafe,
                                               start, DESCRIPTIONS[case], jitter)],
            active=F.candidate_from_chunk("Z5_active", active, rest),
            rejection_time_s=Z5_REJECTION_TIME_S, executed=True,
            recovery=recovery, pos_offset=[0.0] * 6, transition=None,
            transition_duration_s=None, transition_hold_s=None,
            start_posture=list(p0),
            # Z5 publishes chunk 0 alone and then holds its F1 tail, so it
            # never aims at P0+DELTA. No override: the frozen runner's own
            # endpoint bookkeeping for Z5 is left exactly as it was.
            target_final=None)
    return dict(case=case, description=DESCRIPTIONS[case], plan=[],
                candidates=[F.candidate_from_chunk(case, chunk, rest,
                                                   DESCRIPTIONS[case])],
                active=None, rejection_time_s=None, executed=False,
                recovery=recovery, pos_offset=None, transition=None,
                transition_duration_s=None, transition_hold_s=None,
                start_posture=list(p0), target_final=None)
