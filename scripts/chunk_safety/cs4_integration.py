#!/usr/bin/env python3
"""CS4 offline preparation: smooth, filter, check dynamics, then expose plans.

All decisions are made before any live run.  A rejected replacement is never
included in ``PreparedCase.plan``.  The same final waypoints are passed to the
geometric filter, dynamic model, and (later) the runner.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicHermiteSpline

import cs03_common as C
import cs12_smoothing as S
import cs3_cases as K
import cs3_dynamics as D
import cs3_filter as F
import cs3_geometry as G
import cs4_diagnostics as DIAG

CASES = ("I0", "I1", "I2")
REPETITIONS = 3


@dataclass
class PreparedCase:
    plan: list[C.Chunk]
    report: dict


def plan_hash(plan: list[C.Chunk]) -> str:
    encoded = json.dumps(S.plan_dict(plan), sort_keys=True,
                         separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def _paired_plan(condition: str, p0: list[float]) -> tuple[list, list, list]:
    """Use the existing A2 perturbation once; retain the full six-second path.

    The frozen five-chunk M1 raw plan predicts 0.573407 rad/s on chunk 3 at
    the qualified jitter extreme and is infeasible at the 0.5 rad/s gate.
    Chunks 3 and 4 therefore use the existing unperturbed A1 resampling.
    No perturbation magnitude, smoothing parameter, or threshold changes.
    """
    plan, raw, metadata = S.build_plan(condition, p0)
    suffix = [C.build_chunk("A1", k, p0) for k in (3, 4)]
    plan[3:] = suffix
    raw[3:] = [C.build_chunk("A1", k, p0) for k in (3, 4)]
    for k in (3, 4):
        metadata[k]["used_in_final_plan"] = False
        metadata[k]["final_splice_duration_s"] = 0.0
        metadata[k]["final_source"] = "existing A1 resampling"
    for k in range(3):
        metadata[k]["used_in_final_plan"] = True
        metadata[k]["final_splice_duration_s"] = metadata[k]["splice_duration_s"]
    S.validate_plan(plan, p0)
    return plan, raw, metadata


def _candidate(case: str, chunk: C.Chunk, prior: C.Chunk | None,
               p0: list[float]) -> F.Candidate:
    rest = F.StartState.at_rest(p0)
    if prior is None:
        return F.candidate_from_chunk(case, chunk, rest)
    held = F.candidate_from_chunk(case + "_held", prior, rest)
    start = F.reference_state_at(held, C.CHUNK_PERIOD_S)
    jitter = K.jitter_starts_from(prior, case + "_held", C.CHUNK_PERIOD_S, p0)
    return F.candidate_from_chunk(case, chunk, start, jitter_starts=jitter)


def _unsafe_smoothed(p0: list[float], active: C.Chunk) -> F.Candidate:
    """Apply the qualified 0.25 s p/v/a splice to Z5's unsafe replacement.

    The rejected trajectory is intentionally outside the *publication*
    envelope.  Its final waypoints still receive the CS3 geometric test;
    the narrow publication-envelope validator applies to accepted commands.
    """
    raw = K.reach_chunk(p0, K.DELTA_GRIPPER_INTO_ZONE)
    held = F.candidate_from_chunk("I2_active", active, F.StartState.at_rest(p0))
    start = F.reference_state_at(held, K.Z5_REJECTION_TIME_S)
    left = S._point(active, K.Z5_REJECTION_TIME_S - C.CHUNK_SAMPLE_DT_S)
    at_start = S._point(active, K.Z5_REJECTION_TIME_S)
    at_end = S._point(raw, S.SPLICE_S)
    right = S._point(raw, S.SPLICE_S + C.CHUNK_SAMPLE_DT_S)
    curve = S.quintic_splice(
        start.positions, start.velocities,
        S._cubic_acc(left, at_start, K.Z5_REJECTION_TIME_S),
        at_end.positions, at_end.velocities,
        S._cubic_acc(at_end, right, S.SPLICE_S), S.SPLICE_S)
    for point in raw.points:
        if point.time_from_start_s <= S.SPLICE_S + 1e-9:
            q, v, _ = curve.sample(point.time_from_start_s)
            point.positions, point.velocities = q.tolist(), v.tolist()
    jitter = K.jitter_starts_from(active, "I2_active", K.Z5_REJECTION_TIME_S,
                                  p0)
    return F.candidate_from_chunk("I2_unsafe_smoothed", raw, start,
                                  "Z5 zone-reaching replacement after splice",
                                  jitter_starts=jitter)


def _seam_acceleration(plan: list[C.Chunk], p0: list[float]) -> list[float]:
    """Exact cubic acceleration peaks in each 0.30 s replacement window."""
    peaks = []
    for k in range(1, len(plan)):
        held = F.candidate_from_chunk("held", plan[k-1], F.StartState.at_rest(p0))
        start = F.reference_state_at(held, C.CHUNK_PERIOD_S)
        points = [C.ChunkPoint(0.0, list(start.positions),
                               list(start.velocities))] + plan[k].points
        peak = 0.0
        for left, right in zip(points, points[1:]):
            if left.time_from_start_s >= 0.30:
                break
            spline = CubicHermiteSpline(
                [left.time_from_start_s, right.time_from_start_s],
                np.asarray([left.positions, right.positions]),
                np.asarray([left.velocities, right.velocities]), axis=0)
            peak = max(peak, float(np.max(np.abs(spline(
                [left.time_from_start_s, right.time_from_start_s], 2)))))
        peaks.append(peak)
    return peaks


def _prepare(model: G.RobotModel | None = None,
             p0: list[float] | None = None,
             diagnostics: list | None = None) -> dict[str, PreparedCase]:
    """Return only feasible, accepted publication plans; otherwise raise."""
    model = model or G.load_model()
    p0 = p0 or C.load_p0()
    out = {}
    diagnostics = [] if diagnostics is None else diagnostics
    paired_raw = []
    for case, condition in (("I0", "M1"), ("I1", "M2")):
        plan, raw, metadata = _paired_plan(condition, p0)
        paired_raw.append([[(p.time_from_start_s, p.positions, p.velocities)
                            for p in chunk.points] for chunk in raw])
        candidates = [_candidate(case, chunk, plan[k-1] if k else None, p0)
                      for k, chunk in enumerate(plan)]
        decisions = [DIAG.evaluate(candidate, F.CS3_ZONE, model, p0, diagnostics)
                     for candidate in candidates]
        if not all(d.accepted and d.clearance is not None and
                   d.clearance.certified_clearance_m > F.CLEARANCE_MARGIN_M
                   for d in decisions):
            raise RuntimeError(f"{case}: final trajectory failed geometry")
        if any(d.processing_latency_s > F.MAX_FILTER_S_PER_CANDIDATE
               for d in decisions):
            raise RuntimeError(f"{case}: geometric preparation time exceeded")
        dynamics = D.live_plan_report(case, [
            (f"{case}_chunk{k}", candidate, bool(k))
            for k, candidate in enumerate(candidates)])
        D.assert_live_plan_feasible(dynamics)
        C.assert_plan_within_envelope(plan, p0)
        raw_waypoint_hash = hashlib.sha256(json.dumps(
            paired_raw[-1], separators=(",", ":")).encode()).hexdigest()
        out[case] = PreparedCase(plan, dict(
            case=case, raw_waypoint_sha256=raw_waypoint_hash,
            published_plan_sha256=plan_hash(plan),
            smoothing_metadata=metadata, seam_acceleration_rad_s2=
            _seam_acceleration(plan, p0),
            decisions=[d.as_dict() for d in decisions], dynamics=dynamics,
            candidate_diagnostics=[r for r in diagnostics if r["candidate_case"] == case],
            accepted_min_certified_clearance_m=min(
                d.clearance.certified_clearance_m for d in decisions),
            max_filter_latency_s=max(d.processing_latency_s for d in decisions)))
    if paired_raw[0] != paired_raw[1]:
        raise RuntimeError("I0/I1 raw action chunks differ")
    raw_peak = max(out["I0"].report["seam_acceleration_rad_s2"])
    smooth_peak = max(out["I1"].report["seam_acceleration_rad_s2"])
    reduction = 1.0 - smooth_peak / raw_peak
    if reduction < 0.50:
        raise RuntimeError(f"predicted reference acceleration reduction {reduction:.3f} < 0.50")
    for case in ("I0", "I1"):
        out[case].report["paired_predicted_reduction"] = reduction

    # I2: the safe active motion is accepted; the final *smoothed* unsafe
    # replacement is evaluated and rejected; F1 is independently filtered.
    active = K.build_case("Z5", p0, recovery=True)["plan"][0]
    active_candidate = _candidate("I2", active, None, p0)
    accepted = DIAG.evaluate(active_candidate, F.CS3_ZONE, model, p0, diagnostics)
    unsafe_candidate = _unsafe_smoothed(p0, active)
    rejected = DIAG.evaluate(unsafe_candidate, F.CS3_ZONE, model, p0, diagnostics)
    fallback = F.select_fallback("I2", active_candidate,
                                 K.Z5_REJECTION_TIME_S, F.CS3_ZONE, model, p0,
                                 evaluate_fn=lambda candidate, zone, model, p0:
                                 DIAG.evaluate(candidate, zone, model, p0, diagnostics))
    if not accepted.accepted or rejected.accepted or F.REASON_ZONE not in rejected.reasons:
        raise RuntimeError("I2: accepted/unsafe geometric decisions differ from contract")
    if (not fallback.validated or fallback.kind != F.FALLBACK_ACTIVE_TAIL or
        not fallback.trajectory or
        any(abs(v) > 1e-12 for v in fallback.trajectory[-1].velocities)):
        raise RuntimeError("I2: F1 continuation not independently validated")
    if any(d.processing_latency_s > F.MAX_FILTER_S_PER_CANDIDATE
           for d in (accepted, rejected)):
        raise RuntimeError("I2: geometric preparation time exceeded")
    tail = F.active_tail_candidate("I2_F1", active_candidate,
                                   K.Z5_REJECTION_TIME_S)
    dynamics = D.live_plan_report("I2", [
        ("I2_active", active_candidate, False), ("I2_F1", tail, False)])
    D.assert_live_plan_feasible(dynamics)
    C.assert_plan_within_envelope([active], p0)
    out["I2"] = PreparedCase([active], dict(
        case="I2", published_plan_sha256=plan_hash([active]),
        decisions=[accepted.as_dict(), rejected.as_dict()],
        candidate_diagnostics=[r for r in diagnostics if r["candidate_case"].startswith("I2")],
        fallback=fallback.as_dict(), dynamics=dynamics,
        accepted_min_certified_clearance_m=min(
            accepted.clearance.certified_clearance_m,
            fallback.clearance.certified_clearance_m),
        rejected_certified_clearance_m=rejected.clearance.certified_clearance_m,
        max_filter_latency_s=max(accepted.processing_latency_s,
                                 rejected.processing_latency_s)))
    return out


def prepare(model: G.RobotModel | None = None,
            p0: list[float] | None = None,
            diagnostics: list | None = None,
            diagnostics_path: Path | None = None) -> dict[str, PreparedCase]:
    """Prepare plans, persisting completed candidate diagnostics on failure."""
    records = [] if diagnostics is None else diagnostics
    try:
        return _prepare(model, p0, records)
    except Exception as exc:
        try:
            DIAG.persist_failure(records, str(exc), diagnostics_path)
        except Exception as persistence_error:
            exc.add_note(f"diagnostic persistence failed: {persistence_error!r}")
        raise
