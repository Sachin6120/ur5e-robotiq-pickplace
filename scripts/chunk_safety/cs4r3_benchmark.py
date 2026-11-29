#!/usr/bin/env python3
"""Predeclared paired offline benchmark: committed geometry versus current."""

from __future__ import annotations

import json
import math
import statistics
import time
from pathlib import Path
from unittest.mock import patch

import cs03_common as C
import cs3_filter as F
import cs3_geometry as G
import cs3_cases as K
import cs4_diagnostics as DIAG
import cs4_integration as I
import cs4r3_profile as P
from cs4r3_reference import load_baseline_geometry


def summary(values):
    ordered = sorted(values)
    return dict(min=ordered[0], median=statistics.median(ordered),
                p95=ordered[math.ceil(0.95 * len(ordered)) - 1],
                max=ordered[-1])


def main():
    baseline = load_baseline_geometry()
    original_model, optimized_model = baseline.load_model(), G.load_model()
    p0 = C.load_p0()
    candidates = P.candidates(p0)
    active = K.build_case("Z5", p0, recovery=True)["plan"][0]
    candidates.append(I._unsafe_smoothed(p0, active))
    out = (C.REPO / "docs/chunk_safety/results" /
           f"cs4r3_paired_benchmark_{time.strftime('%Y%m%d_%H%M%S')}.json")
    record = dict(stage="CS4R.3", kind="new_offline_paired_benchmark",
                  protocol="CS4R3_OPTIMIZATION_RESULTS.md predeclared protocol",
                  historical_failure_reconstruction=False, repetitions=5,
                  original="HEAD cs3_geometry.py plus memoize=False",
                  optimized="working-tree cs3_geometry.py plus exact candidate-local memoization",
                  rows=[])
    for candidate in candidates:
        for repetition in range(5):
            order = ("original", "optimized") if repetition % 2 == 0 else (
                "optimized", "original")
            for variant in order:
                model = original_model if variant == "original" else optimized_model
                implementation = (baseline.configuration_clearance if
                                  variant == "original" else G.configuration_clearance)
                outer_start = time.perf_counter()
                host_before = DIAG.host_snapshot()
                cpu_start = time.process_time()
                with patch.object(G, "configuration_clearance", implementation):
                    decision = F.evaluate(candidate, F.CS3_ZONE, model, p0,
                                          memoize=(variant == "optimized"))
                cpu_s = time.process_time() - cpu_start
                host_after = DIAG.host_snapshot()
                outer_wall_s = time.perf_counter() - outer_start
                row = dict(candidate_case=candidate.case, candidate_index=candidate.index,
                           repetition=repetition, variant=variant,
                           wall_processing_s=decision.processing_latency_s,
                           process_cpu_s=cpu_s,
                           geometry_evaluations=decision.geometry_evaluations,
                           geometry_sample_coverage=(decision.clearance.samples
                                                     if decision.clearance else 0),
                           exact_cache_hits=decision.cache_hits,
                           exact_cache_hit_rate=(decision.cache_hits /
                               decision.clearance.samples if decision.clearance else 0),
                           outer_wall_s=outer_wall_s,
                           instrumentation_outer_minus_filter_s=(
                               outer_wall_s - decision.processing_latency_s),
                           accepted=decision.accepted, reasons=decision.reasons,
                           host_before=host_before, host_after=host_after)
                record["rows"].append(row)
                out.write_text(json.dumps(record, indent=2) + "\n")
    record["summary"] = {}
    for case in ("I1", "I2_unsafe_smoothed"):
        result = {}
        for variant in ("original", "optimized"):
            rows = [r for r in record["rows"] if r["variant"] == variant and
                    r["candidate_case"] == case]
            result[variant] = dict(
                wall_s=summary([r["wall_processing_s"] for r in rows]),
                cpu_s=summary([r["process_cpu_s"] for r in rows]),
                geometry_evaluations=summary([r["geometry_evaluations"] for r in rows]),
                cache_hit_rate=summary([r["exact_cache_hit_rate"] for r in rows]),
                instrumentation_overhead_s=summary([
                    r["instrumentation_outer_minus_filter_s"] for r in rows]))
        pairs = {}
        for r in record["rows"]:
            if r["candidate_case"] == case:
                pairs.setdefault((r["candidate_index"], r["repetition"]), {})[
                    r["variant"]] = r["wall_processing_s"]
        result["paired_speedup"] = summary([
            p["original"] / p["optimized"] for p in pairs.values()])
        record["summary"][case] = result
    out.write_text(json.dumps(record, indent=2) + "\n")
    print(out)
    print(json.dumps(record["summary"], indent=2))


if __name__ == "__main__":
    main()
