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
"""

from __future__ import annotations

import numpy as np

import cs03_common as C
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
                       p0) -> tuple:
    """Reference states the preceding chunk occupies in the jitter window.

    Publication jitter moves the adoption instant, which under the CS0.3 zero
    `header.stamp` pathway changes WHICH reference state the blend starts
    from. The window is sampled at the filter's own resolution so no reachable
    adoption state is left unchecked.
    """
    held = F.candidate_from_chunk(f"{case}_active", active,
                                  F.StartState.at_rest(p0))
    span = F.ADOPTION_JITTER_S
    count = int(round(span / F.SAMPLE_DT_S))
    states = []
    for step in range(-count, count + 1):
        instant = nominal_s + step * F.SAMPLE_DT_S
        if instant <= 0.0:
            continue
        states.append(F.reference_state_at(held, instant))
    return tuple(states)


def build_case(case: str, p0) -> dict:
    """Everything one case needs, with no simulator and no publication.

    Returns the plan whose accepted output may be executed (empty for the
    offline-only cases), the candidate list to filter, and for Z5 the active
    trajectory and rejection instant the fallback is selected against.
    """
    if case not in CASES:
        raise ValueError(f"unknown CS3 case {case!r}")
    p0 = list(p0)
    rest = F.StartState.at_rest(p0)
    if case in ("Z0", "Z4"):
        offset = (0.0,) * 6 if case == "Z0" else Z4_OFFSET
        plan = nominal_plan(p0, offset)
        candidates = []
        for k, chunk in enumerate(plan):
            if k == 0:
                start, jitter = rest, ()
            else:
                start = F.reference_state_at(
                    F.candidate_from_chunk(f"{case}_c{k-1}", plan[k - 1], rest),
                    C.CHUNK_PERIOD_S)
                jitter = jitter_starts_from(plan[k - 1], f"{case}_c{k-1}",
                                            C.CHUNK_PERIOD_S, p0)
            candidates.append(F.candidate_from_chunk(
                case, chunk, start, DESCRIPTIONS[case], jitter))
        return dict(case=case, description=DESCRIPTIONS[case], plan=plan,
                    candidates=candidates, active=None, rejection_time_s=None,
                    executed=True)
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
            rejection_time_s=Z5_REJECTION_TIME_S, executed=True)
    return dict(case=case, description=DESCRIPTIONS[case], plan=[],
                candidates=[F.candidate_from_chunk(case, chunk, rest,
                                                   DESCRIPTIONS[case])],
                active=None, rejection_time_s=None, executed=False)
