#!/usr/bin/env python3
"""One-shot CS4R offline equivalence and instrumentation overhead record."""

from __future__ import annotations

import json
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

import cs3_filter as F
import cs4_diagnostics as DIAG
import cs4_integration as I

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
OUT = REPO / "docs/chunk_safety/results/cs4r_offline_validation_20261129.json"


def invariant(report):
    """Strip measurements only; compare every decision and model output."""
    obj = json.loads(json.dumps(report))
    obj.pop("candidate_diagnostics", None)
    obj.pop("max_filter_latency_s", None)
    for item in obj["decisions"]:
        item.pop("processing_latency_s", None)
    for item in obj.get("smoothing_metadata", []):
        item.pop("build_wall_s", None)
    return obj


def run():
    result = dict(stage="CS4R.2", mode="offline_only", suites={},
                  baseline_source="current prepare with direct F.evaluate control",
                  instrumentation_source="CS4R DIAG.evaluate wrapper")
    direct = []

    def direct_evaluate(candidate, zone, model, p0, records):
        decision = F.evaluate(candidate, zone, model, p0)
        records.append(dict(candidate_case=candidate.case,
                            candidate_index=candidate.index,
                            wall_processing_s=decision.processing_latency_s))
        return decision

    try:
        with patch.object(DIAG, "evaluate", direct_evaluate):
            start = time.perf_counter()
            reference = I.prepare(diagnostics=direct)
            result["direct_prepare_wall_s"] = time.perf_counter() - start
        traced = []
        start = time.perf_counter()
        instrumented = I.prepare(diagnostics=traced)
        result["instrumented_prepare_wall_s"] = time.perf_counter() - start
        result["candidate_count_direct"] = len(direct)
        result["candidate_count_instrumented"] = len(traced)
        result["direct_candidate_wall_s"] = direct
        result["instrumented_candidate_diagnostics"] = traced
        result["overhead_outer_minus_filter_s"] = dict(
            total=sum(row["instrumentation_outer_minus_filter_s"] for row in traced),
            max=max(row["instrumentation_outer_minus_filter_s"] for row in traced),
            per_candidate=[row["instrumentation_outer_minus_filter_s"]
                           for row in traced])
        result["equivalence"] = {}
        for case in I.CASES:
            left, right = reference[case], instrumented[case]
            result["equivalence"][case] = dict(
                all_non_timing_report_fields=invariant(left.report) == invariant(right.report),
                decisions=[(a["accepted"], a["reasons"]) ==
                           (b["accepted"], b["reasons"])
                           for a, b in zip(left.report["decisions"],
                                           right.report["decisions"])],
                clearances=[a["clearance"] == b["clearance"]
                            for a, b in zip(left.report["decisions"],
                                            right.report["decisions"])],
                trajectory_hash_equal=(left.report["published_plan_sha256"] ==
                                       right.report["published_plan_sha256"]),
                dynamic_feasibility_equal=(left.report["dynamics"] ==
                                           right.report["dynamics"]),
                smoothing_equal=(invariant(left.report).get("smoothing_metadata") ==
                                 invariant(right.report).get("smoothing_metadata")))
    except Exception as exc:
        result["comparison_error"] = repr(exc)

    for name in ("cs4_selftest.py", "cs12r_selftest.py", "cs3r_selftest.py"):
        started = time.perf_counter()
        completed = subprocess.run([sys.executable, str(HERE / name)],
                                   cwd=HERE, capture_output=True, text=True,
                                   timeout=3600)
        log = OUT.with_name("cs4r_" + name.removesuffix(".py") + ".log")
        log.write_text(completed.stdout + completed.stderr)
        result["suites"][name] = dict(returncode=completed.returncode,
                                      wall_s=time.perf_counter()-started,
                                      log=str(log.relative_to(REPO)))

    OUT.write_text(json.dumps(result, indent=2) + "\n")
    ok = ("comparison_error" not in result and
          all(all([row["all_non_timing_report_fields"],
                   all(row["decisions"]), all(row["clearances"]),
                   row["trajectory_hash_equal"],
                   row["dynamic_feasibility_equal"],
                   row["smoothing_equal"]])
              for row in result.get("equivalence", {}).values()) and
          len(result.get("equivalence", {})) == len(I.CASES) and
          all(row["returncode"] == 0 for row in result["suites"].values()))
    print(json.dumps(dict(ok=ok, evidence=str(OUT),
                          suite_returncodes={k:v["returncode"] for k,v in result["suites"].items()},
                          overhead_s=result.get("overhead_outer_minus_filter_s")),
                     indent=2))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(run())
