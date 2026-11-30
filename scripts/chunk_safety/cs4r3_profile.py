#!/usr/bin/env python3
"""New offline CS4R.3 I1 profile; never reconstructs the historical failure."""

from __future__ import annotations

import json
import time
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import numpy as np

import cs03_common as C
import cs3_filter as F
import cs3_geometry as G
import cs4_diagnostics as DIAG
import cs4_integration as I


def candidates(p0):
    plan, _, _ = I._paired_plan("M2", p0)
    return [I._candidate("I1", chunk, plan[index - 1] if index else None, p0)
            for index, chunk in enumerate(plan)]


def profile(candidate, model, p0):
    counts = Counter()
    duration_ns = Counter()
    configurations = Counter()
    original_clearance = G.configuration_clearance
    original_segment = G._segment_box_distance_core
    original_depth = G.segment_box_depth
    original_capsules = model.capsules_in_base
    original_fk = model.link_transforms

    def timed(name, fn, *args):
        start = time.perf_counter_ns()
        try:
            return fn(*args)
        finally:
            duration_ns[name] += time.perf_counter_ns() - start
            counts[name] += 1

    def clearance(m, q, zone):
        configurations[np.asarray(q, dtype=np.float64).tobytes()] += 1
        return timed("configuration_clearance", original_clearance, m, q, zone)

    def segment(a, b, lo, hi):
        return timed("segment_box_distance", original_segment, a, b, lo, hi)

    def depth(a, b, lo, hi):
        return timed("segment_box_depth", original_depth, a, b, lo, hi)

    def capsules(q):
        return timed("capsules_in_base", original_capsules, q)

    def fk(q):
        return timed("link_transforms", original_fk, q)

    host_before = DIAG.host_snapshot()
    cpu_start = time.process_time()
    outer_start = time.perf_counter()
    with patch.object(G, "configuration_clearance", clearance), \
         patch.object(G, "_segment_box_distance_core", segment), \
         patch.object(G, "segment_box_depth", depth), \
         patch.object(model, "capsules_in_base", capsules), \
         patch.object(model, "link_transforms", fk):
        decision = F.evaluate(candidate, F.CS3_ZONE, model, p0)
    outer_wall = time.perf_counter() - outer_start
    cpu = time.process_time() - cpu_start
    return dict(candidate_case=candidate.case, candidate_index=candidate.index,
                candidate_description=candidate.description,
                wall_processing_s=decision.processing_latency_s,
                outer_wall_s=outer_wall, process_cpu_s=cpu,
                geometry_evaluations=counts["configuration_clearance"],
                unique_joint_configurations=len(configurations),
                exact_repeated_evaluations=sum(v - 1 for v in configurations.values()),
                max_identical_configuration_count=max(configurations.values()),
                fk_evaluations=counts["link_transforms"],
                capsule_transformations=counts["capsules_in_base"] * len(G.MODELLED_LINKS),
                segment_box_distance_evaluations=counts["segment_box_distance"],
                segment_box_depth_evaluations=counts["segment_box_depth"],
                inclusive_cost_s={k: v / 1e9 for k, v in duration_ns.items()},
                accepted=decision.accepted, reasons=decision.reasons,
                host_before=host_before, host_after=DIAG.host_snapshot())


def main():
    model, p0 = G.load_model(), C.load_p0()
    rows = [profile(candidate, model, p0) for candidate in candidates(p0)]
    result = dict(stage="CS4R.3", kind="new_diagnostic_profile",
                  historical_failing_candidate="unknown", candidates=rows)
    out = (C.REPO / "docs/chunk_safety/results" /
           f"cs4r3_i1_profile_{time.strftime('%Y%m%d_%H%M%S')}.json")
    out.write_text(json.dumps(result, indent=2) + "\n")
    print(out)
    for row in rows:
        print(row["candidate_index"], row["wall_processing_s"],
              row["process_cpu_s"], row["geometry_evaluations"],
              row["unique_joint_configurations"],
              row["inclusive_cost_s"])


if __name__ == "__main__":
    main()
