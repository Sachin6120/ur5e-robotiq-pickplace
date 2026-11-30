#!/usr/bin/env python3
"""CS4 preserved-evidence analyzer; no simulator or publication side effects."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cs03_analyze as A3
import cs03_common as C
import cs12_analyze as A12
import cs3_analyze as A3Z
import cs3_filter as F
import cs3_geometry as G
import cs4_integration as I


def accepted_clearance_bound(offline: dict) -> float:
    """Bound executed motion only, including I2's independently validated F1."""
    bounds = [d["clearance"]["certified_clearance_m"]
              for d in offline["decisions"] if d["accepted"]]
    if offline["case"] == "I2":
        fallback = offline["fallback"]
        if not fallback["validated"] or fallback["kind"] != F.FALLBACK_ACTIVE_TAIL:
            raise ValueError("I2 has no validated F1 clearance bound")
        bounds.append(fallback["clearance"]["certified_clearance_m"])
    if not bounds or not all(math.isfinite(v) for v in bounds):
        raise ValueError("no finite accepted-trajectory clearance bound")
    return min(bounds)


def measured_fallback_rest(js: dict, fallback: dict,
                           runner_target: list[float]) -> dict:
    """Combine inherited measured-velocity rest with measured F1 endpoint.

    Use the runner's existing 0.010 rad goal tolerance. The F1 terminal
    waypoint is a target, never evidence that the physical joint reached it.
    """
    rest = A3Z.measured_rest_check(js)
    rest["velocity_at_rest"] = rest["at_rest"]
    endpoint = np.asarray(fallback["trajectory"][-1]["positions"], float)
    target = np.asarray(runner_target, float)
    positions = np.asarray(js["pos"], float)
    target_matches = bool(endpoint.shape == target.shape == (len(C.ARM_JOINTS),)
                          and np.isfinite(endpoint).all() and
                          np.isfinite(target).all() and
                          np.max(np.abs(endpoint - target)) <= 1e-12)
    measured_valid = bool(positions.ndim == 2 and positions.shape[1] == len(C.ARM_JOINTS)
                          and len(positions) and np.isfinite(positions[-1]).all())
    error = (float(np.max(np.abs(positions[-1] - endpoint)))
             if target_matches and measured_valid else None)
    rest.update(position_checked=bool(target_matches and measured_valid),
                runner_target_matches_f1=target_matches,
                max_abs_measured_position_error_rad=error,
                position_tolerance_rad=C.CONTROLLER_GOAL_CONSTRAINT_RAD,
                position_at_target=bool(error is not None and
                                        error <= C.CONTROLLER_GOAL_CONSTRAINT_RAD))
    rest["at_rest"] = bool(rest["velocity_at_rest"] and rest["position_at_target"])
    return rest


def analyse_run(folder: Path, model: G.RobotModel) -> dict:
    record = json.loads((folder / "run_record.json").read_text())
    offline = json.loads((folder / "cs4_decisions.json").read_text())
    files = record.get("evidence_files", {})
    case = record["condition"]
    out = dict(case=case, repetition=record["repetition"], folder=str(folder),
               aborted=record["aborted"],
               invalid_reasons=list(record.get("invalid_reasons", [])))
    if not files:
        out["invalid_reasons"].append("missing telemetry evidence")
        out["valid"] = False
        return out
    cs = A3.load_cs(folder / files["controller_state"])
    js = A3.load_js(folder / files["joint_states"])
    published = json.loads((folder / files["published_commands"]).read_text())["chunks"]
    wire = json.loads((folder / files["loopback"]).read_text())["messages"]
    accepted = [d for d in offline["decisions"] if d["accepted"]]
    expected = len(accepted)
    identity = (len(published) == len(wire) == expected and
                all(p["chunk_index"] == k and
                    p["points"] == accepted[k]["candidate"]["waypoints"] and
                    wire[k]["n_points"] == p["n_points"] and
                    wire[k]["first_positions"] == p["points"][0]["positions"] and
                    p["publish_wall_monotonic_s"] <=
                    wire[k]["arrival_wall_monotonic_s"] <
                    (published[k+1]["publish_wall_monotonic_s"]
                     if k+1 < len(published) else math.inf)
                    for k, p in enumerate(published)))
    if not identity:
        out["invalid_reasons"].append("published/wire content or count differs from accepted plan")
    if case == "I2":
        rejected = [d for d in offline["decisions"] if not d["accepted"]]
        if len(rejected) != 1 or F.REASON_ZONE not in rejected[0]["reasons"]:
            out["invalid_reasons"].append("unsafe replacement rejection missing")

    reset_count = 0
    causal = False
    if published and cs["t"]:
        resets = A12.reset_indices(cs, published[0]["publish_wall_monotonic_s"])
        reset_count = len(resets)
        causal = (reset_count == len(published) and
                  all(published[k]["publish_wall_monotonic_s"]
                      <= cs["wall"][i] <
                      (published[k+1]["publish_wall_monotonic_s"]
                       if k+1 < len(published) else math.inf)
                      for k, i in enumerate(resets)))
    if not causal or not record.get("initial_observability", {}).get(
            "initial_reset_observed"):
        out["invalid_reasons"].append("adoption reset not observable/causal")
    span = cs["t"][-1] - cs["t"][0] if len(cs["t"]) >= 2 else 0.0
    coverage = len(cs["t"]) / (span * C.CONTROLLER_UPDATE_RATE_HZ) if span > 0 else 0.0
    gap = max((b-a for a, b in zip(cs["t"], cs["t"][1:])), default=math.inf)
    if coverage < C.MIN_SAMPLE_COVERAGE or gap > C.MAX_SIM_TIME_GAP_S:
        out["invalid_reasons"].append("controller telemetry coverage/gap failed")
    jitter = record.get("publication_jitter_max_abs_s", math.inf)
    if jitter > F.ADOPTION_JITTER_S:
        out["invalid_reasons"].append("adoption jitter outside evaluated grid")
    tracking = A3Z.tracking_check(model, cs, js)
    if not tracking["assumption_valid"] or not tracking["assumption_checked"]:
        out["invalid_reasons"].append("0.010 rad tracking assumption failed")
    velocity = A3Z.live_reference_velocity_check(cs, js)
    if (not velocity["checked"] or not velocity["within_abort_threshold"] or
        velocity["max_abs_reference_vel_rad_s"] is None or
        velocity["max_abs_reference_vel_rad_s"] >= 0.5):
        out["invalid_reasons"].append("reference velocity gate failed")
    measured = np.asarray(js["pos"], float)
    finite = np.all(np.isfinite(measured), axis=1)
    clearances = A3Z._clearances(model, measured[finite], F.CS3_ZONE)
    minimum = float(np.min(clearances)) if len(clearances) else -math.inf
    if minimum <= F.CLEARANCE_MARGIN_M:
        out["invalid_reasons"].append("measured clearance did not exceed 0.050 m")
    # Only accepted motion and the validated F1 tail bound the measured path.
    # The negative clearance of the rejected I2 candidate is never included.
    predicted = accepted_clearance_bound(offline)
    if abs(predicted - offline["accepted_min_certified_clearance_m"]) > 1e-12:
        out["invalid_reasons"].append("accepted clearance summary differs from decisions/F1")
    if minimum < predicted - 1e-9:
        out["invalid_reasons"].append("accepted-trajectory bound exceeded measured clearance")
    rest = (measured_fallback_rest(js, offline["fallback"], record["target_final"])
            if case == "I2" else None)
    if case == "I2" and (not rest["checked"] or not rest["at_rest"]):
        out["invalid_reasons"].append("F1 continuation did not reach measured position/velocity rest")
    if record["aborted"]:
        out["invalid_reasons"].append("run aborted")

    seams = []
    if causal and case in ("I0", "I1"):
        for i in resets[1:]:
            t = cs["t"][i]
            indices = [j for j, stamp in enumerate(cs["t"])
                       if t-A12.SEAM_PRE_S <= stamp <= t+A12.SEAM_POST_S]
            peak = A12._finite_peak(x for j in indices for x in cs["ref_a"][j])
            seams.append(dict(reset_sim_s=t, sample_count=len(indices),
                              peak_abs_ref_acc_rad_s2=peak))
        if len(seams) != 4 or any(s["sample_count"] < 20 for s in seams):
            out["invalid_reasons"].append("replacement seam windows incomplete")
    out.update(valid=not out["invalid_reasons"],
               published=len(published), wire=len(wire), expected=expected,
               observed_resets=reset_count, causal_adoptions=causal,
               coverage=coverage, max_sim_gap_s=gap, jitter_s=jitter,
               tracking=tracking, live_velocity=velocity,
               measured_min_clearance_m=minimum,
               accepted_min_certified_clearance_m=predicted,
               measured_penetration_samples=int(np.count_nonzero(clearances <= 0)),
               rejected_certified_clearance_m=offline.get(
                   "rejected_certified_clearance_m"),
               measured_rest=rest, seams=seams,
               seam_window_s=(dict(pre=A12.SEAM_PRE_S, post=A12.SEAM_POST_S)
                              if case in ("I0", "I1") else None),
               peak_seam_abs_ref_acc_rad_s2=(
                   max(s["peak_abs_ref_acc_rad_s2"] for s in seams)
                   if seams else None))
    return out


def analyse(campaign: Path) -> dict:
    manifest = json.loads((campaign / "campaign_manifest.json").read_text())
    offline = json.loads((campaign / "cs4_offline_gate.json").read_text())
    regression = json.loads((campaign / "production_regression.json").read_text())
    model = G.load_model()
    declared = manifest["declared_runs"]
    runs = [analyse_run(campaign / "runs" / name, model)
            for name in declared if (campaign / "runs" / name / "run_record.json").exists()]
    complete = len(runs) == len(declared) == 9 and not manifest.get("error")
    by_name = {(r["case"], r["repetition"]): r for r in runs}
    pairs = []
    for rep in range(1, I.REPETITIONS+1):
        raw, smooth = by_name.get(("I0", rep)), by_name.get(("I1", rep))
        if raw and smooth and raw["valid"] and smooth["valid"] and \
                raw["peak_seam_abs_ref_acc_rad_s2"] and \
                smooth["peak_seam_abs_ref_acc_rad_s2"] is not None:
            reduction = 1 - (smooth["peak_seam_abs_ref_acc_rad_s2"] /
                             raw["peak_seam_abs_ref_acc_rad_s2"])
        else:
            reduction = None
        pairs.append(dict(repetition=rep, reduction=reduction,
                          pass_gate=reduction is not None and reduction >= 0.50))
    gates = dict(
        nine_valid_runs=bool(complete and all(r["valid"] for r in runs)),
        three_paired_acceleration_reductions=all(p["pass_gate"] for p in pairs),
        no_measured_zone_penetration=bool(complete and all(
            r["measured_penetration_samples"] == 0 for r in runs)),
        measured_clearance_above_050_m=bool(complete and all(
            r["measured_min_clearance_m"] > F.CLEARANCE_MARGIN_M for r in runs)),
        accepted_bound_vs_measured_only=bool(complete and all(
            r["measured_min_clearance_m"] >=
            r["accepted_min_certified_clearance_m"] - 1e-9 for r in runs)),
        reference_velocity_below_05_rad_s=bool(complete and all(
            r["live_velocity"]["checked"] and
            r["live_velocity"]["max_abs_reference_vel_rad_s"] is not None and
            r["live_velocity"]["max_abs_reference_vel_rad_s"] < 0.5
            for r in runs)),
        tracking_at_most_0010_rad=bool(complete and all(
            r["tracking"]["assumption_valid"] for r in runs)),
        three_unsafe_replacements_withheld=bool(complete and all(
            by_name.get(("I2", rep), {}).get("published") == 1 and
            by_name.get(("I2", rep), {}).get("wire") == 1
            for rep in range(1, 4))),
        three_validated_continuations_to_measured_rest=bool(complete and
            offline["I2"]["fallback"]["validated"] and
            offline["I2"]["fallback"]["kind"] == F.FALLBACK_ACTIVE_TAIL and
            offline["I2"]["fallback"]["trajectory"] and
            all(abs(v) <= 1e-12 for v in offline["I2"]["fallback"]
                ["trajectory"][-1]["velocities"]) and all(
            by_name.get(("I2", rep), {}).get("measured_rest", {}).get("at_rest")
            for rep in range(1, 4))),
        production_regression_244=bool(regression.get("passed") and
            regression.get("summary") == ["244", "0", "0", "0"]),
    )
    return dict(verdict="PASS" if all(gates.values()) else "FAIL",
                complete=complete, gates=gates, pairs=pairs, runs=runs,
                regression=regression,
                clearance_comparison="accepted published chunks and validated F1 only; rejected I2 excluded")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--campaign", required=True, type=Path)
    args = parser.parse_args()
    result = analyse(args.campaign)
    C.save_json(args.campaign / "analysis" / "cs4_results.json", result)
    print(f"CS4 {result['verdict']}: {sum(result['gates'].values())}/{len(result['gates'])} gates")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
