#!/usr/bin/env python3
"""Exact offline geometry equivalence across distinct CS3R/CS4 candidates."""

from __future__ import annotations

import json
import hashlib
import time
from pathlib import Path
from unittest.mock import patch

import numpy as np

import cs03_common as C
import cs3_cases as K
import cs3_dynamics as D
import cs3_filter as F
import cs3_geometry as G
import cs4_integration as I
from cs4r3_reference import load_baseline_geometry


def invariant(decision):
    obj = decision.as_dict()
    obj.pop("processing_latency_s")
    return obj


def main():
    baseline = load_baseline_geometry()
    old_model, new_model = baseline.load_model(), G.load_model()
    p0 = C.load_p0()
    out = (C.REPO / "docs/chunk_safety/results" /
           f"cs4r3_equivalence_{time.strftime('%Y%m%d_%H%M%S')}.json")
    report = dict(stage="CS4R.3", kind="offline_exact_equivalence",
                  candidate_rows=[], fallback_rows=[], checks={}, failures=[])

    def save():
        out.write_text(json.dumps(report, indent=2) + "\n")

    def run(candidate, zone=F.CS3_ZONE):
        with patch.object(G, "configuration_clearance", baseline.configuration_clearance):
            old = F.evaluate(candidate, zone, old_model, p0, memoize=False)
        new = F.evaluate(candidate, zone, new_model, p0)
        equal = invariant(old) == invariant(new)
        row = dict(case=candidate.case, index=candidate.index,
                   description=candidate.description,
                   trajectory_sha256=hashlib.sha256(json.dumps(
                       candidate.as_dict(), sort_keys=True).encode()).hexdigest(),
                   accepted=old.accepted, reasons=old.reasons,
                   original_clearance=(old.clearance.certified_clearance_m
                                       if old.clearance else None),
                   optimized_clearance=(new.clearance.certified_clearance_m
                                        if new.clearance else None),
                   limiting_link=(old.clearance.worst_link if old.clearance else None),
                   exact_equal=equal)
        if old.clearance is not None:
            row["dynamic_feasibility"] = D.feasibility(
                D.candidate_velocity_bound(candidate))["feasible"]
        report["candidate_rows"].append(row)
        if not equal:
            report["failures"].append(row)
        save()

    # CS3R: every distinct case candidate, including the Z4 transition and
    # rejected Z1/Z2/Z3/Z5 proposals. F1 is checked below as a fallback.
    built_cases = {case: K.build_case(case, p0, recovery=True) for case in K.CASES}
    for case, built in built_cases.items():
        if built["transition"] is not None:
            run(F.candidate_from_chunk(f"{case}_transition", built["transition"],
                                       F.StartState.at_rest(p0)))
        for candidate in built["candidates"]:
            run(candidate)

    # CS4: all I0/I1 five-chunk plans, I2 active, smoothed unsafe proposal,
    # and independently filtered F1 tail.
    cs4 = {}
    for case, condition in (("I0", "M1"), ("I1", "M2")):
        plan, _, _ = I._paired_plan(condition, p0)
        cs4[case] = plan
        for index, chunk in enumerate(plan):
            run(I._candidate(case, chunk, plan[index - 1] if index else None, p0))
    active = K.build_case("Z5", p0, recovery=True)["plan"][0]
    active_candidate = I._candidate("I2", active, None, p0)
    unsafe = I._unsafe_smoothed(p0, active)
    run(active_candidate)
    run(unsafe)
    run(F.active_tail_candidate("I2_F1", active_candidate,
                                K.Z5_REJECTION_TIME_S))

    for label, active_candidate_, t in (
            ("CS3R_Z5_F1", built_cases["Z5"]["active"],
             K.Z5_REJECTION_TIME_S),
            ("CS4_I2_F1", active_candidate, K.Z5_REJECTION_TIME_S),
            ("F3_no_active", None, K.Z5_REJECTION_TIME_S)):
        with patch.object(G, "configuration_clearance", baseline.configuration_clearance):
            old = F.select_fallback(label, active_candidate_, t,
                                    F.CS3_ZONE, old_model, p0,
                                    evaluate_fn=lambda candidate, zone, model, p0:
                                    F.evaluate(candidate, zone, model, p0,
                                               memoize=False))
        new = F.select_fallback(label, active_candidate_, t,
                                F.CS3_ZONE, new_model, p0)
        row = dict(label=label, kind=old.kind, validated=old.validated,
                   exact_equal=old.as_dict() == new.as_dict())
        report["fallback_rows"].append(row)
        if not row["exact_equal"]:
            report["failures"].append(row)
        save()

    # The same ordered policy must also agree when F1 is unsafe and the
    # brake/no-fallback branches are considered.
    with patch.object(G, "configuration_clearance", baseline.configuration_clearance):
        old = F.select_fallback("adversarial_unsafe_active", unsafe,
                                0.5, F.CS3_ZONE, old_model, p0,
                                evaluate_fn=lambda candidate, zone, model, p0:
                                F.evaluate(candidate, zone, model, p0,
                                           memoize=False))
    new = F.select_fallback("adversarial_unsafe_active", unsafe,
                            0.5, F.CS3_ZONE, new_model, p0)
    row = dict(label="adversarial_unsafe_active", kind=old.kind,
               validated=old.validated, exact_equal=old.as_dict() == new.as_dict())
    report["fallback_rows"].append(row)
    if not row["exact_equal"]:
        report["failures"].append(row)
    save()

    # Static trajectory at a box face whose clearance is 50 mm, then one
    # picometre on either side of the boundary. Both implementations must
    # produce the exact same decision and conservative bound.
    support = max(max(a[0], b[0]) + radius for _, a, b, radius in
                  new_model.capsules_in_base(p0))
    boundary_candidate = F.Candidate(
        case="boundary_50mm", index=0, start=F.StartState.at_rest(p0),
        waypoints=[C.ChunkPoint(0.05, list(p0), [0.0] * 6)],
        description="static exact clearance boundary")
    for delta in (-1e-12, 0.0, 1e-12):
        lower_x = float(support + F.CLEARANCE_MARGIN_M + delta)
        zone = G.KeepOutZone(name=f"boundary_{delta:+g}",
                            lower=(lower_x, -2.0, -2.0),
                            upper=(lower_x + 0.1, 2.0, 2.0))
        run(boundary_candidate, zone)

    # Exact FK and segment-distance checks at deliberately degenerate and
    # near-face geometries, including a capsule touching a box face.
    q_samples = [p0, [0.0] * 6, [v + 1e-12 for v in p0],
                 [v - 1e-12 for v in p0]]
    fk_equal = all(all(np.array_equal(old_model.link_transforms(q)[name],
                                     new_model.link_transforms(q)[name])
                       for name in G.MODELLED_LINKS) for q in q_samples)
    lo, hi = F.CS3_ZONE.bounds()
    segments = [([lo[0], lo[1], lo[2]], [hi[0], hi[1], hi[2]]),
                ([lo[0] - 0.05, lo[1], lo[2]],
                 [lo[0] - 0.05, hi[1], hi[2]]),
                ([lo[0] - 1e-12, lo[1], lo[2]],
                 [lo[0] - 1e-12, hi[1], hi[2]]),
                ([hi[0] + 1e-12, hi[1] + 1e-12, hi[2] + 1e-12],
                 [hi[0] + 0.1, hi[1] + 0.1, hi[2] + 0.1]),
                ([lo[0], lo[1], lo[2]], [lo[0], lo[1], lo[2]])]
    segment_equal = all(
        baseline.segment_box_distance(a, b, lo, hi)[0] ==
        G.segment_box_distance(a, b, lo, hi)[0] and
        np.array_equal(baseline.segment_box_distance(a, b, lo, hi)[1],
                       G.segment_box_distance(a, b, lo, hi)[1])
        for a, b in segments)
    report["checks"] = dict(
        fk_exact_for_4_boundary_configurations=fk_equal,
        segment_distance_exact_for_5_adversarial_segments=segment_equal,
        cs4_plan_hashes={case: I.plan_hash(plan) for case, plan in cs4.items()},
        cs4_dynamic_feasibility={case: D.live_plan_report(case, [
            (f"{case}_chunk{k}", I._candidate(case, chunk,
             plan[k - 1] if k else None, p0), bool(k))
            for k, chunk in enumerate(plan)])["feasible"]
            for case, plan in cs4.items()})
    if not fk_equal or not segment_equal:
        report["failures"].append("boundary primitive mismatch")
    save()
    print(out)
    print(json.dumps(dict(candidate_count=len(report["candidate_rows"]),
                          fallback_count=len(report["fallback_rows"]),
                          failures=len(report["failures"]),
                          checks=report["checks"]), indent=2))
    return 0 if not report["failures"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
