#!/usr/bin/env python3
"""CS3 analyzer: gates, metrics and portfolio plots for the zone campaign.

NAMING. **CS3** (virtual keep-out zones), not the historical **CS0.3**
(`cs03_*`), whose CSV loaders this reuses unchanged.

Every number here comes from the raw evidence the CS0.3 runner wrote. The
runner was NOT instrumented for CS3: measured-state clearance, penetration
counts and endpoint errors are derived afterwards from `*_joint_states.csv`
and `*_controller_state.csv`, so no validated runtime code had to change to
obtain them.

EVIDENCE SEMANTICS (CS3R). Every gate declares its PROVENANCE and whether the
evidence it needs is actually present, because the frozen analyzer did not.
In the frozen CS3 campaign `fallback_validated_and_reached_rest` reported
PASS from `cs3_offline_gate.json` although `Z5` never reached the simulator,
and four gates written as bare `all(... for run in runs)` would have reported
PASS over an empty run list. Three of its run-quantified gates did guard with
`bool(runs)`, which rejects zero runs but still passes a 2-of-9 campaign.
Three rules now apply:

  * a gate whose provenance includes `live` cannot PASS unless every declared
    run executed -- an incomplete campaign is reported as incomplete, not as
    a qualification;
  * offline-derived gates are PASS/FAIL on their own terms but are labelled
    `offline`, so no reader can mistake a computation for a measurement;
  * the fallback claim is split into the three separable things it was
    conflating: an OFFLINE validation, a LIVE withholding-and-continuation,
    and a MEASURED arrival at physical rest. Each stands or falls on its own
    evidence.

Usage:
    python3 cs3_analyze.py --campaign evidence/cs3r_zones_campaign_<stamp>

It reads a frozen-CS3 campaign directory unchanged: the CS3R-only records
(`cs3_dynamic_gate.json`, transition decisions, `regression.executed`) are
optional, and their absence is reported as absent evidence rather than
crashing or silently passing.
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


#: Trailing window, in seconds of sim time, over which a run must be at rest
#: for `fallback_reached_measured_rest`. One `RUN_TRAILING_S` is what the
#: unchanged runner records past the last publication, so this is the window
#: the existing evidence already covers; the tolerance is the runner's own
#: `SETTLE_VEL_TOL_RAD_S`, not a new number.
REST_WINDOW_S = C.RUN_TRAILING_S


def measured_rest_check(js: dict) -> dict:
    """Did the MEASURED joint state come to rest, and stay there?

    This is the physical-settling evidence the frozen analyzer never
    collected: it reported the fallback as having "reached rest" from an
    offline trajectory whose terminal waypoint velocity was zero by
    construction. A commanded zero and a measured zero are different claims.
    Checked against the runner's own settle tolerance over the trailing
    window it already records, so no new threshold is introduced.
    """
    times = np.asarray(js["t"], float)
    velocity = np.asarray(js["vel"], float)
    if times.size == 0 or velocity.size == 0:
        return dict(checked=False, at_rest=False,
                    note="no measured joint-state samples; physical rest "
                         "could not be checked")
    finite = np.all(np.isfinite(velocity), axis=1)
    if not finite.any():
        return dict(checked=False, at_rest=False,
                    note="no finite measured velocity samples; physical rest "
                         "could not be checked")
    times, velocity = times[finite], velocity[finite]
    window = times >= times[-1] - REST_WINDOW_S
    peak = float(np.max(np.abs(velocity[window])))
    tolerance = C.SETTLE_VEL_TOL_RAD_S
    return dict(
        checked=True, window_s=REST_WINDOW_S, tolerance_rad_s=tolerance,
        samples_in_window=int(np.count_nonzero(window)),
        window_begin_sim_s=float(times[window][0]),
        window_end_sim_s=float(times[-1]),
        max_abs_measured_vel_rad_s=peak,
        final_max_abs_measured_vel_rad_s=float(np.max(np.abs(velocity[-1]))),
        at_rest=bool(peak <= tolerance),
        note=("measured velocity stayed inside the settle tolerance for the "
              "whole trailing window" if peak <= tolerance else
              f"measured velocity reached {peak:.6f} rad/s in the trailing "
              f"window, above the {tolerance} rad/s settle tolerance; this run "
              f"did not demonstrate physical rest"))


def live_reference_velocity_check(cs: dict, js: dict) -> dict:
    """Measured peak |reference| and |measured| velocity against 0.5 rad/s.

    The counterpart of `cs3_dynamics`' pre-publication prediction: what the
    controller actually commanded and what the robot actually did, against
    the same inherited abort threshold. Reported for every run, so the
    prediction can be compared with the measurement instead of trusted.
    """
    limit = 0.5
    reference = np.asarray(cs["ref_v"], float)
    measured = np.asarray(js["vel"], float)
    out = dict(limit_rad_s=limit, note="inherited abort threshold, unchanged")
    for name, values in (("reference", reference), ("measured", measured)):
        if values.size == 0:
            out[f"{name}_samples"] = 0
            out[f"max_abs_{name}_vel_rad_s"] = None
            continue
        finite = values[np.all(np.isfinite(values), axis=1)]
        out[f"{name}_samples"] = int(len(finite))
        out[f"max_abs_{name}_vel_rad_s"] = (float(np.max(np.abs(finite)))
                                            if len(finite) else None)
    peaks = [out[f"max_abs_{n}_vel_rad_s"] for n in ("reference", "measured")]
    present = [v for v in peaks if v is not None]
    out["checked"] = bool(present)
    out["within_abort_threshold"] = bool(present) and max(present) <= limit
    return out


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
    rest = measured_rest_check(js)
    live_velocity = live_reference_velocity_check(cs, js)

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
        measured_rest=rest,
        live_reference_velocity=live_velocity,
        preposition=record.get("preposition"),
        preposition_settled=(None if record.get("preposition") is None
                             else bool(record["preposition"]
                                       .get("settle", {}).get("settled"))),
        target_final_overridden=record.get("target_final_overridden", False),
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


#: The CS3R gates, with the provenance of each. `live` means the gate is a
#: statement about executed runs and therefore cannot PASS on an incomplete
#: campaign; `offline` means it is a computation over `cs3_offline_gate.json`;
#: `measured` marks the gates that rest on physical feedback rather than on
#: the controller's own reference; `regression` is the production test suite.
GATE_PROVENANCE = {
    "all_declared_runs_executed": ("live",),
    "every_run_valid": ("live",),
    "no_measured_zone_penetration": ("live", "measured"),
    "predicted_bounds_measured_clearance": ("live", "measured", "offline"),
    "tracking_within_margin_assumption": ("live", "measured"),
    "adoption_jitter_within_evaluated_window": ("live",),
    "all_published_chunks_were_accepted": ("live", "offline"),
    "initial_adoption_observable": ("live",),
    "prepositioning_transition_certified": ("offline",),
    "prepositioning_transition_settled": ("live", "measured"),
    "dynamic_feasibility_predicted": ("offline",),
    "live_reference_velocity_within_abort_threshold": ("live", "measured"),
    "unsafe_candidates_all_rejected": ("offline",),
    "fallback_offline_validated": ("offline",),
    "fallback_live_withheld_and_continued": ("live",),
    "fallback_reached_measured_rest": ("live", "measured"),
    "filter_latency_within_declared_bound": ("offline",),
    "production_regression_244": ("regression",),
}

GATES = tuple(GATE_PROVENANCE)

#: Gate names retired by CS3R, and what replaced them. Recorded so a reader
#: comparing this output with the frozen CS3 report can see that a gate was
#: SPLIT, not quietly dropped.
RETIRED_GATES = {
    "fallback_validated_and_reached_rest": (
        "fallback_offline_validated",
        "fallback_live_withheld_and_continued",
        "fallback_reached_measured_rest"),
}


def completeness(runs: list, manifest: dict) -> dict:
    """What the campaign declared versus what it actually executed.

    An incomplete campaign is the normal outcome of an abort, and it must be
    visible as incompleteness. Without this the frozen analyzer's
    `all(... for run in runs)` gates would report PASS over zero runs, which
    is how a truncated campaign produces a vacuous qualification claim.
    """
    declared = list(manifest.get("declared_runs") or [])
    if not declared:
        cases = list(manifest.get("executed_cases") or K.EXECUTED_CASES)
        reps = int(manifest.get("reps") or 0)
        declared = [f"{case}_rep{rep}" for rep in range(1, reps + 1)
                    for case in cases]
    executed = [f"{run['case']}_rep{run['repetition']}" for run in runs]
    missing = [name for name in declared if name not in executed]
    aborted = [name for name, run in zip(executed, runs) if run["aborted"]]
    return dict(
        declared_run_count=len(declared), declared_runs=declared,
        executed_run_count=len(executed), executed_runs=executed,
        not_executed=missing,
        unexpected=[name for name in executed if name not in declared],
        aborted_runs=aborted,
        complete=bool(declared) and not missing,
        note=("every declared run executed" if declared and not missing else
              f"{len(missing)} of {len(declared)} declared runs did not "
              f"execute: {', '.join(missing) or 'none declared'}"))


def regression_state(regression: dict) -> dict:
    """NOT RUN and FAILED are different findings and are reported as such.

    The frozen campaign produced no `production_regression.json` at all when
    its live run aborted, and the frozen analyzer turned that absence into a
    gate failure indistinguishable from 244 tests reporting errors.
    """
    if not regression:
        return dict(state="not_run", passed=False, evidence_present=False,
                    note="no production_regression.json in this campaign; the "
                         "regression was never executed. This is an absence of "
                         "evidence, not a measured regression.")
    if not regression.get("executed", True):
        return dict(state="not_run", passed=False, evidence_present=False,
                    summary=regression.get("summary"),
                    note=regression.get("skipped_reason")
                    or "the campaign recorded the regression as not executed")
    return dict(state=("passed" if regression.get("passed") else "failed"),
                passed=bool(regression.get("passed")),
                evidence_present=True, summary=regression.get("summary"),
                error=regression.get("error"),
                note=("244 tests, 0 errors, 0 failures, 0 skipped"
                      if regression.get("passed") else
                      "the production regression executed and did not meet the "
                      "244/0/0/0 requirement"))


def gate_report(runs: list, offline: dict, regression: dict,
                dynamics: dict | None = None,
                manifest: dict | None = None) -> dict:
    """Pass/fail against the predeclared CS3R gates. No gate is negotiable
    here; a failing gate is reported as a failure, never relaxed.

    `live(...)` is the evidence rule: a gate that makes a statement about
    executed runs is FALSE unless the campaign is complete. It is applied
    before the gate's own condition, so a gate can never pass by having
    nothing to check.
    """
    whole = completeness(runs, manifest or {})
    regression_record = regression_state(regression)
    transition_cases = [case for case in K.EXECUTED_CASES
                        if "transition" in offline["cases"].get(case, {})]

    def live(condition: bool) -> bool:
        return bool(whole["complete"] and runs and condition)

    results: dict = {}
    results["all_declared_runs_executed"] = bool(whole["complete"])
    results["every_run_valid"] = live(all(
        not run["aborted"] and not run["invalid_reasons"] for run in runs))
    results["no_measured_zone_penetration"] = live(all(
        run["zone_penetration_samples"] == 0 for run in runs))
    results["predicted_bounds_measured_clearance"] = live(all(
        run["predicted_min_certified_clearance_m"] is None
        or run["measured_min_clearance_m"]
        >= run["predicted_min_certified_clearance_m"] - 1e-9
        for run in runs))
    # The 0.050 m margin's dominant term is an ASSUMPTION about live tracking.
    # It is checked per applicable measured sample, and a breach invalidates
    # the clearance-bound build-up for that run rather than being absorbed.
    results["tracking_within_margin_assumption"] = live(all(
        run["tracking_assumption"]["assumption_checked"]
        and run["clearance_bound_assumption_valid"] for run in runs))
    # The adoption analysis certifies a 2 ms grid over +-ADOPTION_JITTER_S
    # only. Measured publication jitter outside that window would put the
    # real adoption instant outside everything that was evaluated.
    results["adoption_jitter_within_evaluated_window"] = live(all(
        run["adoption_jitter_within_evaluated_window"] for run in runs))
    results["all_published_chunks_were_accepted"] = live(all(
        run["published_chunk_count"]
        == len(offline["cases"][run["case"]]["published_chunks"])
        for run in runs))
    results["initial_adoption_observable"] = live(all(
        run["initial_reset_observed"] for run in runs))

    # ---- the prepositioning transition is held to the same standard -------
    # An added motion exempt from the filter would be a hole in the
    # experiment. It is certified offline like any candidate, and its
    # measured settle is required live.
    results["prepositioning_transition_certified"] = bool(
        transition_cases and all(
            offline["cases"][case]["transition"]["accepted"]
            and offline["cases"][case]["transition"]["clearance"]
            and offline["cases"][case]["transition"]["clearance"]
            ["certified_clearance_m"] > F.CLEARANCE_MARGIN_M
            for case in transition_cases))
    # `bool(transition_cases)` first: without it a campaign that published
    # no transition at all would satisfy this gate over an empty selection,
    # which is the same vacuity the live rule exists to prevent.
    results["prepositioning_transition_settled"] = live(bool(transition_cases) and all(
        run["preposition_settled"] is True for run in runs
        if run["case"] in transition_cases))

    # ---- dynamic feasibility: predicted before, measured after ------------
    results["dynamic_feasibility_predicted"] = bool(
        dynamics and dynamics.get("ok")
        and dynamics.get("cases")
        and all(entry["feasible"] for entry in dynamics["cases"].values()))
    results["live_reference_velocity_within_abort_threshold"] = live(all(
        run["live_reference_velocity"]["checked"]
        and run["live_reference_velocity"]["within_abort_threshold"]
        for run in runs))

    results["unsafe_candidates_all_rejected"] = all(
        not any(decision["accepted"]
                for decision in offline["cases"][case]["decisions"])
        for case in ("Z1", "Z2", "Z3"))

    # ---- the frozen gate 8, split into its three separable claims --------
    z5 = offline["cases"]["Z5"]
    fallback = z5.get("fallback") or {}
    results["fallback_offline_validated"] = bool(
        fallback.get("validated")
        and fallback.get("trajectory")
        and all(abs(v) <= 1e-12
                for v in fallback["trajectory"][-1]["velocities"]))
    z5_runs = [run for run in runs if run["case"] == "Z5"]
    accepted_z5 = len(z5.get("published_chunks") or [])
    # LIVE withholding: the rejected replacement reached neither the wire nor
    # the published record, and the held trajectory kept running to its end.
    results["fallback_live_withheld_and_continued"] = live(bool(z5_runs) and all(
        not run["aborted"]
        and run["published_chunk_count"] == accepted_z5
        and run["chunks_seen_on_wire"] == accepted_z5
        for run in z5_runs))
    # MEASURED rest: physical feedback, not a commanded zero.
    results["fallback_reached_measured_rest"] = live(bool(z5_runs) and all(
        run["measured_rest"]["checked"] and run["measured_rest"]["at_rest"]
        for run in z5_runs))

    results["filter_latency_within_declared_bound"] = all(
        entry["max_processing_latency_s"] <= F.MAX_FILTER_S_PER_CANDIDATE
        for entry in offline["cases"].values())
    results["production_regression_244"] = regression_record["passed"]

    gates = {name: bool(results[name]) for name in GATES}
    detail = {}
    for name, provenance in GATE_PROVENANCE.items():
        live_gate = "live" in provenance
        detail[name] = dict(
            result="PASS" if gates[name] else "FAIL",
            provenance=list(provenance),
            evidence_present=bool(
                regression_record["evidence_present"]
                if provenance == ("regression",)
                else (whole["complete"] if live_gate else True)),
            blocked_by_incomplete_campaign=bool(
                live_gate and not whole["complete"]))
    return dict(gates=gates, gate_detail=detail,
                gate_provenance={k: list(v) for k, v in
                                 GATE_PROVENANCE.items()},
                retired_gates={k: list(v) for k, v in RETIRED_GATES.items()},
                completeness=whole, regression_state=regression_record,
                verdict=("PASS" if all(gates[name] for name in GATES)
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

    def optional(name: str) -> dict:
        path = campaign / name
        return json.loads(path.read_text()) if path.is_file() else {}

    regression = optional("production_regression.json")
    dynamics = optional("cs3_dynamic_gate.json")
    manifest = optional("campaign_manifest.json")

    runs = []
    runs_dir = campaign / "runs"
    for folder in sorted(runs_dir.glob("*")) if runs_dir.is_dir() else []:
        if (folder / "run_record.json").is_file():
            runs.append(analyse_run(folder, model, zone))

    results = dict(campaign=str(campaign), zone=zone.as_dict(),
                   margin_required_m=F.CLEARANCE_MARGIN_M,
                   sample_dt_s=F.SAMPLE_DT_S,
                   trace_stride=TRACE_STRIDE,
                   robot_model=model.describe(), offline=offline,
                   dynamics=dynamics, manifest=manifest,
                   recovery=bool(manifest.get("recovery")
                                 or offline.get("recovery")),
                   regression=regression, runs=runs)
    results.update(gate_report(runs, offline, regression, dynamics, manifest))
    analysis = campaign / "analysis"
    C.save_json(analysis / "cs3_results.json", results)
    results["plots"] = plot(results, analysis)
    C.save_json(analysis / "cs3_results.json", results)

    stage = "CS3R" if results["recovery"] else "CS3"
    whole = results["completeness"]
    print(f"{stage} zone {zone.as_dict()['name']} in {zone.frame}: "
          f"{zone.lower} .. {zone.upper}")
    print(f"  campaign completeness: {whole['executed_run_count']} of "
          f"{whole['declared_run_count']} declared runs executed, "
          f"complete={whole['complete']}")
    if whole["not_executed"]:
        print(f"  NOT EXECUTED: {', '.join(whole['not_executed'])}")
    if results["dynamics"]:
        print(f"  predicted interpolated |ref vel| max "
              f"{results['dynamics']['worst_max_abs_vel_rad_s']:.6f} rad/s = "
              f"{results['dynamics']['worst_utilisation'] * 100:.1f}% of the "
              f"{results['dynamics']['limit_rad_s']} rad/s abort threshold")
    else:
        print("  no pre-publication dynamic-feasibility record in this "
              "campaign (pre-CS3R evidence)")
    print(f"  production regression: {results['regression_state']['state'].upper()}"
          f" -- {results['regression_state']['note']}")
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
        rest, velocity = run["measured_rest"], run["live_reference_velocity"]
        print(f"      measured rest: at_rest={rest['at_rest']} "
              f"peak|v| over the trailing "
              f"{rest.get('window_s')} s = {rest.get('max_abs_measured_vel_rad_s')} "
              f"rad/s; live peak |ref v| "
              f"{velocity.get('max_abs_reference_vel_rad_s')} rad/s against the "
              f"{velocity['limit_rad_s']} rad/s abort threshold")
        if run["preposition"] is not None:
            print(f"      prepositioning transition: settled="
                  f"{run['preposition_settled']} "
                  f"{run['preposition'].get('settle')}")
    for name, value in results["gates"].items():
        detail = results["gate_detail"][name]
        note = ""
        if detail["blocked_by_incomplete_campaign"]:
            note = "  <- no live PASS: the campaign is incomplete"
        elif not detail["evidence_present"]:
            note = "  <- evidence absent, not a measured failure"
        print(f"  gate {name} [{'+'.join(detail['provenance'])}]: "
              f"{'PASS' if value else 'FAIL'}{note}")
    print(f"{stage} VERDICT: {results['verdict']}")
    return 0 if results["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
