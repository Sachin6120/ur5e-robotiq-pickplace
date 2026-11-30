#!/usr/bin/env python3
"""CS0.4 analysis-pipeline round trip: offline, no simulator, no ROS runtime.

Generates synthetic evidence whose true answer is KNOWN BY CONSTRUCTION, runs
the real cs04_analyze.py over it, and asserts the analysis recovers that
answer. It validates the ANALYSIS, not the controller.

WHY THIS EXISTS
    CS0.3 lost a qualification result to a parser defect that was found only
    after the campaign had run -- its C3C `qualification_results.json` came
    back NEEDS_CORRECTION and had to be rescued by preserved-evidence
    reanalysis (PROJECT_STATE.md, Stage-3C C3C). A seam detector, a CSV
    parser or an aggregation that is quietly wrong costs a whole campaign.
    This test is the cheap way to find that class of defect: it costs seconds
    and no simulator time.

WHAT A PASS MEANS
    The pipeline parses the evidence layout, finds every seam by its
    time_from_start reset, measures each blend duration, applies the
    blend-offset correction, aggregates per condition and recovers the
    predeclared exponents. That is all.

WHAT A PASS DOES NOT MEAN
    Nothing about the real controller. The generator IS the model, so the
    model cannot be falsified here. Only a live campaign can test whether the
    controller obeys 1/dt^2, and if the live result disagrees with the model
    the LIVE result wins (AGENTS.md: the live observation wins).

    The generator also has no sub-control-period phase jitter, so it CANNOT
    reproduce CS0.3's A1 effect -- the condition where timing is the whole
    signal. B6's synthetic seams therefore come out at the reference
    curvature and nearly constant, which is a limitation of the generator and
    is asserted as such below rather than passed off as a prediction.

    python3 scripts/chunk_safety/cs04_pipeline_test.py
"""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs04_common as C
import cs04_synthetic as S

HERE = Path(__file__).resolve().parent
FAILURES: list[str] = []
CHECKS = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global CHECKS
    CHECKS += 1
    if not ok:
        FAILURES.append(f"{name}{(': ' + detail) if detail else ''}")
    print(f"  [{'ok ' if ok else 'FAIL'}] {name}"
          + (f"  {detail}" if detail and not ok else ""))


def close(a: float, b: float, tol: float) -> bool:
    try:
        return abs(a - b) <= tol
    except TypeError:
        return False


def main() -> int:
    print("CS0.4 analysis-pipeline round trip (no simulator, no ROS runtime)\n")
    tmp = Path(tempfile.mkdtemp(prefix="cs04_pipeline_"))
    try:
        return run(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def run(tmp: Path) -> int:
    campaign = tmp / "campaign"
    print("generating synthetic evidence (a MODEL, not a measurement):")
    S.generate_campaign(campaign, C.CONDITIONS, reps=3,
                        adoption_latency_s=0.002)
    n_runs = len(list(campaign.rglob("run_record.json")))
    check("the generator wrote one record per planned run", n_runs == 27,
          f"{n_runs}")

    print("\nrunning the real cs04_analyze.py over it:")
    proc = subprocess.run(
        [sys.executable, "-I", str(HERE / "cs04_analyze.py"),
         "--campaign", str(campaign)],
        capture_output=True, text=True, timeout=1800)
    if proc.returncode != 0:
        check("cs04_analyze.py exits cleanly", False,
              proc.stderr.strip()[-1500:])
        return finish()
    check("cs04_analyze.py exits cleanly", True)

    an = campaign / "analysis"
    conds = json.loads((an / "cs04_conditions.json").read_text())
    tests = json.loads((an / "cs04_prediction_tests.json").read_text())
    runs = json.loads((an / "cs04_per_run_results.json").read_text())

    # ---- parsing and validity -------------------------------------------
    check("every synthetic run parses as valid",
          all(r.get("usable") for r in runs),
          str([f"{r['condition']}r{r['repetition']}: {r.get('invalid_reasons')}"
               for r in runs if not r.get("usable")])[:400])
    check("all nine conditions are aggregated", len(conds) == 9, f"{len(conds)}")
    total = sum(c.get("seams_observed", 0) for c in conds.values())
    check("399 seams are found, matching the contract's planned total",
          total == 399, f"{total}")
    for name in C.CONDITIONS:
        cond = C.condition(name)
        want = cond.n_seams * 3
        got = conds[name].get("seams_observed", 0)
        check(f"{name}: {want} seams found by the time_from_start reset",
              got == want, f"{got}")
        check(f"{name}: no seam is missing its reset",
              all(r.get("seams_without_reset") == 0
                  for r in runs if r["condition"] == name))

    # ---- the empty-array rule, end to end --------------------------------
    r0 = next(r for r in runs if r["condition"] == "B1")
    pop = r0["field_population_observed_lengths"]
    check("reference pos/vel/acc round-trip as populated (length 6)",
          pop["len_ref_pos"] == [6] and pop["len_ref_vel"] == [6]
          and pop["len_ref_acc"] == [6], str(pop)[:200])
    check("an EMPTY array round-trips as empty, never as zeros",
          pop["len_ref_eff"] == [0] and pop["len_fb_acc"] == [0]
          and pop["len_out_vel"] == [0], str(pop)[:200])
    check("error.velocities is detected as identically zero and excluded",
          r0["error_velocities_identically_zero"] is True
          and r0["error_velocities_excluded"] is True)

    # ---- blend timing recovered from the data ----------------------------
    for name in ("B1", "B2", "B3", "B7"):
        cond = C.condition(name)
        got = conds[name]["blend_duration_mean_s"]
        check(f"{name}: measured blend duration recovers dt + one control "
              f"period ({cond.predicted_dt_eff_s} s)",
              close(got, cond.predicted_dt_eff_s, 1e-6), f"{got:.6f}")
        off = conds[name]["sample_offset_median_control_periods"]
        check(f"{name}: the first observed sample sits one control period "
              f"into the blend", close(off, 1.0, 1e-6), f"{off}")
        decay = conds[name]["first_sample_decay_factor_mean"]
        check(f"{name}: the recovered decay factor matches the closed form "
              f"{cond.first_sample_decay_factor:.4f}",
              close(decay, cond.first_sample_decay_factor, 1e-4),
              f"{decay:.6f}")

    # ---- like-for-like comparison must be exact --------------------------
    for name in ("B1", "B2", "B3", "B4", "B5", "B7"):
        c = conds[name]
        check(f"{name}: predicting a(tau) at the measured offset matches the "
              f"observation to numerical precision",
              c["model_at_sample_abs_error_max"] < 1e-6,
              f"{c['model_at_sample_abs_error_max']:.3e}")
        cond = C.condition(name)
        # Two different normalisations of the same bias, and they are easy to
        # confuse. The decay factor is observed/a(0), so the shortfall is
        # (1 - decay) OF a(0). But model_rel_error_max divides by the
        # OBSERVED value, so the figure it reports is (1/decay - 1), which is
        # larger. Asserting the right one is the point of this check.
        shortfall_of_a0 = 1.0 - cond.first_sample_decay_factor
        rel_to_observed = 1.0 / cond.first_sample_decay_factor - 1.0
        check(f"{name}: the naive a(0) comparison carries exactly the "
              f"predicted bias, {100 * rel_to_observed:.1f}% when normalised "
              f"by the observation ({100 * shortfall_of_a0:.1f}% of a(0))",
              close(c["model_rel_error_max"], rel_to_observed, 1e-3),
              f"{c['model_rel_error_max']:.5f} vs {rel_to_observed:.5f}")
        check(f"{name}: observed magnitude matches the predicted "
              f"as-first-observed value",
              close(c["seam_abs_a_mean"],
                    cond.predicted_seam_acc_at_first_sample_rad_s2(), 0.05),
              f"{c['seam_abs_a_mean']:.4f} vs "
              f"{cond.predicted_seam_acc_at_first_sample_rad_s2():.4f}")

    # ---- the three predeclared exponents ---------------------------------
    p2 = tests["prediction_2_exponent"]
    for key, want, label in (
            ("measured_fit_raw_vs_nominal_dt", -1.6266, "raw vs nominal dt"),
            ("measured_fit_raw_vs_measured_dt_eff", -1.7836,
             "raw vs measured dt_eff"),
            ("measured_fit_blend_offset_corrected", -2.0000,
             "blend-offset corrected")):
        got = p2[key]["n"]
        check(f"the pipeline recovers {label} = {want:+.4f}",
              close(got, want, 1e-3), f"{got:+.6f}")
        check(f"  and its fit is near-perfect on noise-free input "
              f"(R2 > 0.997)", p2[key]["r2"] > 0.997,
              f"R2 {p2[key]['r2']:.6f}")
    check("the corrected exponent equals the predeclared -2.00",
          close(p2["measured_fit_blend_offset_corrected"]["n"],
                p2["predeclared_n_blend_offset_corrected"], 1e-3))
    check("the model's own first-sample exponent equals the raw measured one "
          "-- so the raw -1.78 is explained, not anomalous",
          close(p2["model_own_exponent_at_first_sample"]["n"],
                p2["measured_fit_raw_vs_measured_dt_eff"]["n"], 1e-3),
          f"{p2['model_own_exponent_at_first_sample']['n']:.4f} vs "
          f"{p2['measured_fit_raw_vs_measured_dt_eff']['n']:.4f}")
    check("the predeclared raw fit excluding B3 (-1.86) is recovered",
          close(p2["measured_fit_raw_vs_measured_dt_eff_excluding_B3"]["n"],
                -1.86, 0.02),
          f"{p2['measured_fit_raw_vs_measured_dt_eff_excluding_B3']['n']:.4f}")

    # ---- Prediction 3: period independence -------------------------------
    p3 = tests["prediction_3_period_independence"]
    check("the period sweep recovers a constant seam magnitude",
          p3["observed_spread_over_mean"] < 1e-6,
          f"{p3['observed_spread_over_mean']:.3e}")
    check("across a 4.33x change in seam count",
          close(p3["seam_count_ratio"], 39 / 9, 1e-9),
          f"{p3['seam_count_ratio']:.4f}")

    # ---- Prediction 4: eps linearity -------------------------------------
    p4 = tests["prediction_4_eps_linearity"]
    check("the B7/B3 ratio is recovered as exactly 0.200",
          close(p4["observed_ratio"], 0.200, 1e-6),
          f"{p4['observed_ratio']:.6f}")

    # ---- Prediction 5: the artefact floor --------------------------------
    p5 = tests["prediction_5_resolvability"]
    check("both baselines produce a measured floor",
          len(p5["cs04_measured_floor_per_baseline"]) == 2,
          str(p5["cs04_measured_floor_per_baseline"]))
    check("the floor is reported per baseline so a spacing artefact is "
          "separable from a seam effect",
          p5["floor_moved_with_spacing"] is not None)

    # ---- Prediction 6 and the generator's own declared limitation --------
    p6 = tests["prediction_6_consistent_chunks"]
    check("B6's 117 consistent-chunk seams are all found",
          p6["seams_observed"] == 117, f"{p6['seams_observed']}")
    check("B6's relative model error is suppressed as not meaningful, the way "
          "CS0.3 recorded 'n/m, signal ~ error' for its A1",
          conds["B6"]["model_rel_error_max"] is None
          or _isnan(conds["B6"]["model_rel_error_max"]),
          str(conds["B6"]["model_rel_error_max"]))
    # The generator has NO sub-control-period phase jitter, so it cannot
    # reproduce the A1 effect. Assert that limitation explicitly rather than
    # letting a near-zero spread look like a result.
    check("GENERATOR LIMITATION, asserted not glossed: with no phase jitter "
          "B6's synthetic spread collapses, so this round trip CANNOT test "
          "CS0.3's A1 repeatability finding",
          p6["spread_over_mean_across_runs"] < 0.05,
          f"spread {p6['spread_over_mean_across_runs']:.4f} -- a live "
          f"campaign is required for the A1 question")

    # ---- the synthetic banner must survive into the evidence -------------
    rec = json.loads(
        (campaign / "runs" / "B1_rep1" / "run_record.json").read_text())
    check("every synthetic run record carries the NOT-A-MEASUREMENT banner",
          "SYNTHETIC" in rec and "NOT A MEASUREMENT" in rec["SYNTHETIC"])
    check("the synthetic run record states its own input latency, so the "
          "round trip is auditable",
          close(rec["synthetic_inputs"]["adoption_latency_s"], 0.002, 1e-12))
    return finish()


def _isnan(v) -> bool:
    try:
        return math.isnan(v)
    except TypeError:
        return True


def finish() -> int:
    print(f"\n{CHECKS} checks, {len(FAILURES)} failure(s)")
    for f in FAILURES:
        print(f"  FAIL {f}")
    if not FAILURES:
        print("\nThe ANALYSIS pipeline is sound. This says nothing about the "
              "real controller:\nonly a live campaign can test the 1/dt^2 "
              "law, and if it disagrees with the\nmodel the LIVE result wins.")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
