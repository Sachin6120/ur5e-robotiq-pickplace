#!/usr/bin/env python3
"""CS3 analyzer: gates, metrics and portfolio plots for the zone campaign.

NAMING. **CS3** (virtual keep-out zones), not the historical **CS0.3**
(`cs03_*`), whose CSV loaders this reuses unchanged.

Every number here comes from the raw evidence the unchanged CS0.3 runner
wrote. The runner was NOT instrumented for CS3: measured-state clearance,
penetration counts and endpoint errors are derived afterwards from
`*_joint_states.csv` and `*_controller_state.csv`, so no validated runtime
code had to change to obtain them.

Usage:
    python3 cs3_analyze.py --campaign evidence/cs3_zones_campaign_<stamp>
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cs03_analyze as A3
import cs03_common as C
import cs3_cases as K
import cs3_filter as F
import cs3_geometry as G

#: Sub-sampling of the 500 Hz recordings for the clearance traces. Clearance
#: evaluation costs about half a millisecond per configuration, so a 7.5 s run
#: at full rate would be ~3750 evaluations per stream per run; 10 keeps every
#: 20 ms, which is far finer than the motion's own time constants. Declared in
#: the contract; the extrema are additionally taken over the FULL rate so no
#: penetration can hide between trace samples.
TRACE_STRIDE = 10


def _clearances(model: G.RobotModel, rows, zone: G.KeepOutZone) -> np.ndarray:
    out = np.empty(len(rows), float)
    for index, row in enumerate(rows):
        out[index] = G.configuration_clearance(model, row, zone).clearance_m
    return out


def tracking_check(model: G.RobotModel, cs: dict, js: dict) -> dict:
    """Verify the 0.0100 rad/joint tracking assumption behind the 50 mm margin.

    The margin's dominant term is `TRACKING_ALLOWANCE_RAD x sum(R_j)`. That is
    an ASSUMPTION about the live system, so it is checked here against every
    applicable measured sample rather than taken on trust, and if it is
    exceeded the clearance-bound assumption is reported INVALID for that run.

    "Applicable" means every recorded `/joint_states` sample whose measured
    position is a finite six-vector and which can be paired with a
    `/arm_controller/controller_state` sample carrying a finite six-vector
    reference. The two streams are both nominally 500 Hz but are separate
    callbacks, so they are paired by nearest sim-time; the pairing gap is
    reported so a bad pairing cannot masquerade as a small error.
    """
    reference = np.asarray(cs["ref_p"], float)
    reference_time = np.asarray(cs["t"], float)
    valid_reference = np.all(np.isfinite(reference), axis=1)
    measured = np.asarray(js["pos"], float)
    measured_time = np.asarray(js["t"], float)
    valid_measured = np.all(np.isfinite(measured), axis=1)
    allowance = F.TRACKING_ALLOWANCE_RAD
    reach_sum = float(sum(model.joint_reach_bound_m.values()))
    if not valid_reference.any() or not valid_measured.any():
        return dict(samples_checked=0, assumption_checked=False,
                    allowance_rad=allowance, reach_sum_m_per_rad=reach_sum,
                    assumption_valid=False,
                    note="no paired finite reference and measured samples; the "
                         "tracking assumption could not be checked")
    reference = reference[valid_reference]
    reference_time = reference_time[valid_reference]
    measured = measured[valid_measured]
    measured_time = measured_time[valid_measured]
    index = np.clip(np.searchsorted(reference_time, measured_time), 1,
                    len(reference_time) - 1)
    left = np.abs(measured_time - reference_time[index - 1])
    right = np.abs(reference_time[index] - measured_time)
    paired = np.where(left <= right, index - 1, index)
    gap = np.minimum(left, right)
    error = np.abs(measured - reference[paired])
    per_joint = error.max(axis=0)
    worst = int(np.unravel_index(int(np.argmax(error)), error.shape)[0])
    worst_joint = int(np.argmax(per_joint))
    exceeding = int(np.count_nonzero(error.max(axis=1) > allowance))
    peak = float(np.max(error))
    return dict(
        samples_checked=int(len(error)), assumption_checked=True,
        allowance_rad=allowance, reach_sum_m_per_rad=reach_sum,
        max_abs_error_rad=peak,
        max_abs_error_joint=C.ARM_JOINTS[worst_joint],
        max_abs_error_sim_time_s=float(measured_time[worst]),
        per_joint_max_abs_error_rad={C.ARM_JOINTS[j]: float(per_joint[j])
                                     for j in range(len(C.ARM_JOINTS))},
        samples_exceeding_allowance=exceeding,
        max_pairing_gap_s=float(np.max(gap)),
        tracking_margin_consumed_m=peak * reach_sum,
        tracking_margin_budget_m=allowance * reach_sum,
        assumption_valid=bool(exceeding == 0),
        note=("tracking assumption holds for every applicable sample"
              if exceeding == 0 else
              f"TRACKING ASSUMPTION EXCEEDED on {exceeding} of {len(error)} "
              f"applicable samples (peak {peak:.6f} rad against the "
              f"{allowance} rad allowance); the {F.CLEARANCE_MARGIN_M} m "
              f"clearance-margin build-up is INVALID for this run and its "
              f"certified clearances must not be read as lower bounds on the "
              f"executed motion"))


def analyse_run(folder: Path, model: G.RobotModel, zone: G.KeepOutZone) -> dict:
    record = json.loads((folder / "run_record.json").read_text())
    files = record["evidence_files"]
    cs = A3.load_cs(folder / files["controller_state"])
    js = A3.load_js(folder / files["joint_states"])
    published = json.loads((folder / files["published_commands"]).read_text())
    decisions = json.loads((folder / "cs3_filter_decisions.json").read_text())

    measured = np.asarray(js["pos"], float)
    finite_measured = np.all(np.isfinite(measured), axis=1)
    reference = np.asarray(cs["ref_p"], float)
    finite_reference = np.all(np.isfinite(reference), axis=1)

    measured_clearance = _clearances(model, measured[finite_measured], zone)
    reference_clearance = _clearances(model, reference[finite_reference], zone)
    measured_time = np.asarray(js["t"], float)[finite_measured]
    reference_time = np.asarray(cs["t"], float)[finite_reference]

    penetrations = measured_clearance <= 0.0
    deepest = 0.0
    if penetrations.any():
        worst_index = int(np.argmin(measured_clearance))
        deepest = float(G.configuration_clearance(
            model, measured[finite_measured][worst_index],
            zone).penetration_depth_m)

    latency = decisions.get("max_processing_latency_s")
    single = [entry["processing_latency_s"] for entry in decisions["decisions"]]
    predicted = [entry["clearance"]["certified_clearance_m"]
                 for entry in decisions["decisions"]
                 if entry.get("clearance")]

    tracking = tracking_check(model, cs, js)

    final = record.get("final_posture")
    target = record.get("target_final")
    endpoint = (float(np.max(np.abs(np.asarray(final, float)
                                    - np.asarray(target, float))))
                if final and target else None)
    return dict(
        case=record["condition"], repetition=record["repetition"],
        folder=str(folder), aborted=record["aborted"],
        invalid_reasons=record["invalid_reasons"],
        chunks_published=record.get("chunks_published"),
        chunks_seen_on_wire=record.get("chunks_seen_on_wire"),
        initial_reset_observed=record.get("initial_observability", {})
        .get("initial_reset_observed"),
        max_abs_tracking_error_rad=record.get("max_abs_tracking_error_rad"),
        max_abs_tracking_error_joint=record.get("max_abs_tracking_error_joint"),
        tracking_assumption=tracking,
        clearance_bound_assumption_valid=tracking["assumption_valid"],
        adoption_jitter_within_evaluated_window=(
            record.get("publication_jitter_max_abs_s") is not None
            and abs(record["publication_jitter_max_abs_s"])
            <= F.ADOPTION_JITTER_S),
        final_posture_max_err_rad=record.get("final_posture_max_err_rad"),
        endpoint_error_rad=endpoint,
        publication_jitter_max_abs_s=record.get("publication_jitter_max_abs_s"),
        predicted_min_certified_clearance_m=(min(predicted) if predicted else None),
        measured_min_clearance_m=float(np.min(measured_clearance)),
        measured_max_clearance_m=float(np.max(measured_clearance)),
        reference_min_clearance_m=float(np.min(reference_clearance)),
        zone_penetration_samples=int(np.count_nonzero(penetrations)),
        zone_penetration_max_depth_m=deepest,
        measured_samples=int(len(measured_clearance)),
        reference_samples=int(len(reference_clearance)),
        filter_max_processing_latency_s=latency,
        filter_processing_latency_s=single,
        published_chunk_count=len(published["chunks"]),
        trace=dict(
            measured_time_s=measured_time[::TRACE_STRIDE].tolist(),
            measured_clearance_m=measured_clearance[::TRACE_STRIDE].tolist(),
            reference_time_s=reference_time[::TRACE_STRIDE].tolist(),
            reference_clearance_m=reference_clearance[::TRACE_STRIDE].tolist(),
            publish_sim_s=[chunk["publish_sim_s"] for chunk in published["chunks"]],
            t0_sim_s=published.get("t0_sim_s")),
    )


GATES = (
    "every_run_valid",
    "no_measured_zone_penetration",
    "predicted_bounds_measured_clearance",
    "tracking_within_margin_assumption",
    "adoption_jitter_within_evaluated_window",
    "all_published_chunks_were_accepted",
    "unsafe_candidates_all_rejected",
    "fallback_validated_and_reached_rest",
    "filter_latency_within_declared_bound",
    "initial_adoption_observable",
    "production_regression_244",
)


def gate_report(runs: list, offline: dict, regression: dict) -> dict:
    """Pass/fail against the predeclared CS3 gates. No gate is negotiable here;
    a failing gate is reported as a failure, never relaxed."""
    results: dict = {}
    results["every_run_valid"] = bool(runs) and all(
        not run["aborted"] and not run["invalid_reasons"] for run in runs)
    results["no_measured_zone_penetration"] = all(
        run["zone_penetration_samples"] == 0 for run in runs)
    results["predicted_bounds_measured_clearance"] = all(
        run["predicted_min_certified_clearance_m"] is None
        or run["measured_min_clearance_m"]
        >= run["predicted_min_certified_clearance_m"] - 1e-9
        for run in runs)
    # The 0.050 m margin's dominant term is an ASSUMPTION about live tracking.
    # It is checked per applicable measured sample, and a breach invalidates
    # the clearance-bound build-up for that run rather than being absorbed.
    results["tracking_within_margin_assumption"] = bool(runs) and all(
        run["tracking_assumption"]["assumption_checked"]
        and run["clearance_bound_assumption_valid"] for run in runs)
    # The adoption analysis certifies a 2 ms grid over +-ADOPTION_JITTER_S
    # only. Measured publication jitter outside that window would put the
    # real adoption instant outside everything that was evaluated.
    results["adoption_jitter_within_evaluated_window"] = bool(runs) and all(
        run["adoption_jitter_within_evaluated_window"] for run in runs)
    results["all_published_chunks_were_accepted"] = all(
        run["published_chunk_count"]
        == len(offline["cases"][run["case"]]["published_chunks"])
        for run in runs)
    results["unsafe_candidates_all_rejected"] = all(
        not any(decision["accepted"]
                for decision in offline["cases"][case]["decisions"])
        for case in ("Z1", "Z2", "Z3"))
    z5 = offline["cases"]["Z5"]
    fallback = z5.get("fallback") or {}
    results["fallback_validated_and_reached_rest"] = bool(
        fallback.get("validated")
        and fallback.get("trajectory")
        and all(abs(v) <= 1e-12
                for v in fallback["trajectory"][-1]["velocities"]))
    results["filter_latency_within_declared_bound"] = all(
        entry["max_processing_latency_s"] <= F.MAX_FILTER_S_PER_CANDIDATE
        for entry in offline["cases"].values())
    results["initial_adoption_observable"] = all(
        run["initial_reset_observed"] for run in runs)
    results["production_regression_244"] = bool(regression.get("passed"))
    return dict(gates={name: bool(results[name]) for name in GATES},
                verdict=("PASS" if all(results[name] for name in GATES)
                         else "FAIL"))


def plot(results: dict, out_dir: Path) -> list:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    margin = F.CLEARANCE_MARGIN_M

    figure, axes = plt.subplots(len(K.EXECUTED_CASES), 1, figsize=(9, 10),
                                sharex=True)
    axes = np.atleast_1d(axes)
    for axis, case in zip(axes, K.EXECUTED_CASES):
        for run in results["runs"]:
            if run["case"] != case:
                continue
            trace = run["trace"]
            t0 = trace["t0_sim_s"] or 0.0
            axis.plot([t - t0 for t in trace["measured_time_s"]],
                      trace["measured_clearance_m"], lw=0.9,
                      label=f"measured rep{run['repetition']}")
            axis.plot([t - t0 for t in trace["reference_time_s"]],
                      trace["reference_clearance_m"], lw=0.7, ls="--",
                      label=f"commanded rep{run['repetition']}")
        axis.axhline(margin, color="darkorange", lw=1.0, ls=":",
                     label=f"required margin {margin:.3f} m")
        axis.axhline(0.0, color="crimson", lw=1.0,
                     label="zone surface (clearance 0)")
        axis.set_ylabel("clearance [m]")
        axis.set_title(f"{case} — {K.DESCRIPTIONS[case]}", fontsize=10)
        axis.grid(alpha=0.3)
    axes[-1].set_xlabel("time since first published chunk [s]")
    axes[0].legend(fontsize=7, ncol=3, loc="upper left")
    figure.suptitle("CS3 virtual keep-out zone: clearance to "
                    f"{results['zone']['name']} in {results['zone']['frame']}")
    figure.tight_layout()
    path = out_dir / "cs3_clearance_traces.png"
    figure.savefig(path, dpi=160)
    plt.close(figure)
    written.append(str(path))

    figure, (left, right) = plt.subplots(1, 2, figsize=(11, 4.5))
    cases = list(K.CASES)
    predicted = []
    for case in cases:
        values = [entry["clearance"]["certified_clearance_m"]
                  for entry in results["offline"]["cases"][case]["decisions"]
                  if entry.get("clearance")]
        predicted.append(min(values) if values else np.nan)
    colours = ["seagreen" if results["offline"]["cases"][c]["expectation"]
               == "all_accepted" else "crimson" for c in cases]
    left.bar(cases, predicted, color=colours)
    left.axhline(margin, color="darkorange", ls=":", lw=1.2,
                 label=f"required margin {margin:.3f} m")
    left.axhline(0.0, color="black", lw=1.0)
    left.set_ylabel("worst certified clearance [m]")
    left.set_title("Filter decision per case\n(green accepted, red rejected)",
                   fontsize=10)
    left.legend(fontsize=8)
    left.grid(alpha=0.3, axis="y")

    latencies = [results["offline"]["cases"][c]["max_processing_latency_s"]
                 for c in cases]
    right.bar(cases, latencies, color="steelblue")
    right.axhline(F.MAX_FILTER_S_PER_CANDIDATE, color="darkorange", ls=":",
                  lw=1.2, label=f"declared bound "
                                f"{F.MAX_FILTER_S_PER_CANDIDATE:.2f} s")
    right.set_ylabel("worst per-candidate filter latency [s]")
    right.set_title("Measured filter processing time", fontsize=10)
    right.legend(fontsize=8)
    right.grid(alpha=0.3, axis="y")
    figure.tight_layout()
    path = out_dir / "cs3_decisions_and_latency.png"
    figure.savefig(path, dpi=160)
    plt.close(figure)
    written.append(str(path))
    return written


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--campaign", type=Path, required=True)
    args = parser.parse_args()
    campaign = args.campaign
    model = G.load_model()
    zone = F.CS3_ZONE

    offline_path = campaign / "cs3_offline_gate.json"
    if not offline_path.is_file():
        print(f"no offline gate record at {offline_path}", file=sys.stderr)
        return 1
    offline = json.loads(offline_path.read_text())
    regression_path = campaign / "production_regression.json"
    regression = (json.loads(regression_path.read_text())
                  if regression_path.is_file() else {})

    runs = []
    for folder in sorted((campaign / "runs").glob("*")):
        if (folder / "run_record.json").is_file():
            runs.append(analyse_run(folder, model, zone))

    results = dict(campaign=str(campaign), zone=zone.as_dict(),
                   margin_required_m=F.CLEARANCE_MARGIN_M,
                   sample_dt_s=F.SAMPLE_DT_S,
                   trace_stride=TRACE_STRIDE,
                   robot_model=model.describe(), offline=offline,
                   regression=regression, runs=runs)
    results.update(gate_report(runs, offline, regression))
    analysis = campaign / "analysis"
    C.save_json(analysis / "cs3_results.json", results)
    results["plots"] = plot(results, analysis)
    C.save_json(analysis / "cs3_results.json", results)

    print(f"CS3 zone {zone.as_dict()['name']} in {zone.frame}: "
          f"{zone.lower} .. {zone.upper}")
    for run in runs:
        tracking = run["tracking_assumption"]
        print(f"  {run['case']} rep{run['repetition']}: "
              f"predicted>={run['predicted_min_certified_clearance_m']} "
              f"measured_min={run['measured_min_clearance_m']:.6f} "
              f"penetration_samples={run['zone_penetration_samples']} "
              f"max_depth={run['zone_penetration_max_depth_m']:.6f} "
              f"endpoint={run['endpoint_error_rad']}")
        print(f"      tracking: peak={tracking.get('max_abs_error_rad')} rad on "
              f"{tracking.get('max_abs_error_joint')} over "
              f"{tracking.get('samples_checked')} applicable samples, "
              f"{tracking.get('samples_exceeding_allowance')} above the "
              f"{tracking['allowance_rad']} rad allowance; margin consumed "
              f"{tracking.get('tracking_margin_consumed_m')} of "
              f"{tracking.get('tracking_margin_budget_m')} m; "
              f"clearance-bound assumption "
              f"{'VALID' if run['clearance_bound_assumption_valid'] else 'INVALID'}")
        if not run["clearance_bound_assumption_valid"]:
            print(f"      {tracking['note']}", file=sys.stderr)
    for name, value in results["gates"].items():
        print(f"  gate {name}: {'PASS' if value else 'FAIL'}")
    print(f"CS3 VERDICT: {results['verdict']}")
    return 0 if results["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
