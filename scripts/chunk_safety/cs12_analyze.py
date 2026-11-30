#!/usr/bin/env python3
"""Offline CS1/CS2 analysis of low-rate CS0.3-path replacement evidence."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

import cs03_analyze as A3
import cs03_common as C
import cs12_smoothing as S

SEAM_PRE_S = 0.020
SEAM_POST_S = 0.300  # 0.25 s splice plus the following 0.05 s segment
MIN_REDUCTION = 0.50
MAX_TRACKING_RAD = 0.020
MAX_ENDPOINT_RAD = 0.010
CONTINUITY_TOL = 1e-8


def reset_indices(cs: dict, first_pub_wall: float) -> list[int]:
    """Ordered observed resets after first publication, independent of /clock."""
    tfs = cs["ref_tfs"]
    return [i for i in range(1, len(tfs))
            if cs["wall"][i] >= first_pub_wall
            and tfs[i] is not None and tfs[i-1] is not None
            and tfs[i] < tfs[i-1] - 1e-9]


def _finite_peak(values) -> float:
    xs = [abs(x) for x in values if x is not None and math.isfinite(x)]
    return max(xs) if xs else float("nan")


def _samplewise_max(matrix: list[list[float]]) -> list[float]:
    return [_finite_peak(row) for row in matrix]


def _derivative_matrix(times: list[float], matrix: list[list[float]]) -> list[list[float]]:
    cols = [C.central_diff(times, A3.column(matrix, j)) for j in range(len(C.ARM_JOINTS))]
    return [list(x) for x in zip(*cols)]


def _derived_stream(path: Path, cs: dict, js: dict) -> dict:
    ref_a = _samplewise_max(cs["ref_a"])
    ref_jerk = _samplewise_max(_derivative_matrix(cs["t"], cs["ref_a"]))
    meas_a = _samplewise_max(_derivative_matrix(js["t"], js["vel"]))
    meas_jerk = _samplewise_max(_derivative_matrix(js["t"],
        _derivative_matrix(js["t"], js["vel"])))
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["sim_time_s", "source", "peak_abs_acc_rad_s2", "peak_abs_jerk_rad_s3"])
        for t, a, j in zip(cs["t"], ref_a, ref_jerk):
            w.writerow([t, "controller_reference", a, j])
        for t, a, j in zip(js["t"], meas_a, meas_jerk):
            w.writerow([t, "joint_state_estimate", a, j])
    return dict(ref_acc_peak=_finite_peak(ref_a), ref_jerk_peak=_finite_peak(ref_jerk),
                measured_acc_peak=_finite_peak(meas_a),
                measured_jerk_peak=_finite_peak(meas_jerk),
                note="measured derivatives are estimates; compare against M0 motion artefact floor")


def _continuity(metadata: dict) -> tuple[bool, float]:
    residual = 0.0
    for m in metadata["per_chunk"]:
        if not m["splice_duration_s"]:
            continue
        curve = S.QuinticSplice(m["splice_duration_s"], np.asarray(m["coefficients"]))
        for t, boundary in ((0.0, m["start"]), (curve.duration_s, m["end"])):
            q, v, a = curve.sample(t)
            residual = max(residual, *(
                float(np.max(np.abs(actual - np.asarray(boundary[key]))))
                for actual, key in ((q, "p"), (v, "v"), (a, "a"))))
    return residual <= CONTINUITY_TOL, residual


def analyse_run(run_dir: Path) -> dict:
    record = json.loads((run_dir / "run_record.json").read_text())
    cond, rep = record["condition"], record["repetition"]
    out = dict(condition=cond, repetition=rep, run_dir=str(run_dir),
               invalid_reasons=list(record.get("invalid_reasons", [])),
               aborted=record.get("aborted", False))
    files = record.get("evidence_files")
    if not files:
        out["invalid_reasons"].append("run lacks telemetry evidence")
        out["valid"] = False
        return out
    cs = A3.load_cs(run_dir / files["controller_state"])
    js = A3.load_js(run_dir / files["joint_states"])
    pub = json.loads((run_dir / files["published_commands"]).read_text())["chunks"]
    wire = json.loads((run_dir / files["loopback"]).read_text())["messages"]
    meta = json.loads((run_dir / "splice_metadata.json").read_text())
    if len(cs["t"]) < 2 or len(js["t"]) < 2 or not pub:
        out["invalid_reasons"].append("insufficient samples or no publication")
        out["valid"] = False
        return out

    # At 1 Hz each reset must be causally after its publication and before
    # the next. Ordinal pairing is used only when counts and these wall-clock
    # bounds agree. Sim-time publication brackets caused CS0.4's false labels.
    resets = reset_indices(cs, pub[0]["publish_wall_monotonic_s"])
    ordered = len(resets) == len(pub) == len(wire)
    events = []
    if ordered:
        for k, i in enumerate(resets):
            wall = cs["wall"][i]
            lo = pub[k]["publish_wall_monotonic_s"]
            hi = pub[k+1]["publish_wall_monotonic_s"] if k+1 < len(pub) else math.inf
            same_wire = (wire[k]["n_points"] == pub[k]["n_points"] and
                         wire[k]["first_positions"] == pub[k]["points"][0]["positions"] and
                         lo <= wire[k]["arrival_wall_monotonic_s"] < hi)
            if not (lo <= wall < hi and pub[k]["chunk_index"] == k and same_wire):
                ordered = False
            events.append(dict(chunk_index=k, reset_sim_s=cs["t"][i],
                reset_sample_wall_s=wall, publish_sim_s=pub[k]["publish_sim_s"],
                publish_wall_s=lo, loopback_wall_s=wire[k]["arrival_wall_monotonic_s"],
                sampled_sim_latency_s=cs["t"][i]-pub[k]["publish_sim_s"],
                sampled_wall_latency_s=wall-lo,
                note="sample callback time, not exact controller receipt time"))
    out["replacement"] = dict(published=len(pub), wire=len(wire),
        observed_resets=len(resets), ordered_wall_causality=ordered, events=events,
        per_message_identity_claimed=ordered)
    if not ordered:
        out["invalid_reasons"].append("replacement identity/causal order unverified")
    if len(pub) != (1 if cond == "M0" else S.N_CHUNKS):
        out["invalid_reasons"].append("wrong number of published chunks")

    span = cs["t"][-1] - cs["t"][0]
    gaps = [b-a for a, b in zip(cs["t"], cs["t"][1:])]
    coverage = len(cs["t"]) / (span*C.CONTROLLER_UPDATE_RATE_HZ) if span > 0 else 0.0
    max_gap = max(gaps, default=math.inf)
    out["sampling"] = dict(controller_state_count=len(cs["t"]), coverage=coverage,
                           max_sim_gap_s=max_gap)
    if coverage < C.MIN_SAMPLE_COVERAGE or max_gap > C.MAX_SIM_TIME_GAP_S:
        out["invalid_reasons"].append("controller telemetry coverage/gap failed")
    if any(len(row) != len(C.ARM_JOINTS) or any(x is None or not math.isfinite(x) for x in row)
           for row in cs["ref_a"] + cs["ref_p"] + cs["fb_p"]):
        out["invalid_reasons"].append("reference/feedback field incomplete")
        out["valid"] = False
        return out
    if any(len(row) != len(C.ARM_JOINTS) or any(x is None or not math.isfinite(x) for x in row)
           for row in js["vel"]):
        out["invalid_reasons"].append("joint-state velocity field incomplete")
        out["valid"] = False
        return out
    if not math.isfinite(meta["prepare_wall_s"]):
        out["invalid_reasons"].append("nonfinite preparation latency")
    max_build = max(m["build_wall_s"] for m in meta["per_chunk"])
    out["processing"] = dict(prepare_wall_s=meta["prepare_wall_s"],
        max_splice_build_wall_s=max_build, limit_s=S.MAX_PLAN_BUILD_S_PER_CHUNK,
        added_motion_delay_s=0.0, note="plan prepared before homing/motion")
    if max_build > S.MAX_PLAN_BUILD_S_PER_CHUNK:
        out["invalid_reasons"].append("splice processing bound exceeded")
    continuous, residual = _continuity(meta)
    out["planned_continuity"] = dict(pass_boundary_pva=continuous,
                                      max_residual=residual)
    if not continuous:
        out["invalid_reasons"].append("planned splice P/V/A boundary mismatch")

    tracking = max(abs(a-b) for rp, fp in zip(cs["ref_p"], cs["fb_p"])
                   for a, b in zip(rp, fp) if a is not None and b is not None)
    target = [record["p0"][j] + C.DELTA[j] for j in range(len(C.ARM_JOINTS))]
    final = record.get("final_posture")
    endpoint = (max(abs(final[j]-target[j]) for j in range(len(target)))
                if final and len(final) == len(target) and all(math.isfinite(x) for x in final)
                else math.inf)
    out["tracking_max_rad"] = tracking
    out["endpoint_error_common_target_rad"] = endpoint
    if not math.isfinite(tracking) or tracking > MAX_TRACKING_RAD or endpoint > MAX_ENDPOINT_RAD:
        out["invalid_reasons"].append("tracking or common-target endpoint threshold failed")
    out["published_jitter_max_s"] = record["publication_jitter_max_abs_s"]
    if (not math.isfinite(out["published_jitter_max_s"]) or
        out["published_jitter_max_s"] > C.MAX_PUBLISH_JITTER_S):
        out["invalid_reasons"].append("publication jitter exceeded 50 ms")

    seams = []
    if ordered:
        for event in events[1:]:
            t0 = event["reset_sim_s"]
            ids = [i for i, t in enumerate(cs["t"])
                   if t0-SEAM_PRE_S <= t <= t0+SEAM_POST_S]
            peak = _finite_peak(x for i in ids for x in cs["ref_a"][i])
            seams.append(dict(chunk_index=event["chunk_index"], reset_sim_s=t0,
                              sample_count=len(ids), peak_abs_ref_acc_rad_s2=peak))
    out["seams"] = seams
    out["peak_seam_abs_ref_acc_rad_s2"] = _finite_peak(
        s["peak_abs_ref_acc_rad_s2"] for s in seams) if seams else None
    if cond != "M0" and (len(seams) != S.N_CHUNKS-1 or
                         any(s["sample_count"] < 20 for s in seams)):
        out["invalid_reasons"].append("seam window not observable")
    out["derived"] = _derived_stream(run_dir / "derived_acceleration_jerk.csv", cs, js)
    out["valid"] = not out["invalid_reasons"]
    return out


def attach_nominal_deviation(runs: list[dict]) -> None:
    """Report commanded reference deviation from M0 at common motion time."""
    by = {(r["condition"], r["repetition"]): r for r in runs}
    for rep in range(1, 4):
        base = by.get(("M0", rep))
        if base is None or not (Path(base["run_dir"]) / "run_record.json").exists():
            continue
        def stream(r):
            folder = Path(r["run_dir"])
            record = json.loads((folder / "run_record.json").read_text())
            cs = A3.load_cs(folder / record["evidence_files"]["controller_state"])
            t0 = record["t0_sim_s"]
            return np.asarray(cs["t"])-t0, np.asarray(cs["ref_p"], dtype=float)
        try:
            bt, bq = stream(base)
        except (KeyError, TypeError, FileNotFoundError, ValueError):
            continue
        for cond in S.CONDITIONS:
            r = by.get((cond, rep))
            if r is None:
                continue
            try:
                t, q = stream(r)
                keep = (t >= max(0.0, bt[0])) & (t <= min(C.MOTION_T_S, bt[-1]))
                if not keep.any():
                    continue
                nominal = np.column_stack([np.interp(t[keep], bt, bq[:, j])
                                           for j in range(len(C.ARM_JOINTS))])
                r["max_reference_deviation_from_M0_rad"] = float(
                    np.max(np.abs(q[keep]-nominal)))
            except (KeyError, TypeError, FileNotFoundError, ValueError):
                continue


def paired_results(runs: list[dict]) -> list[dict]:
    by = {(r["condition"], r["repetition"]): r for r in runs}
    pairs = []
    for raw_name, smooth_name in (("M1", "M2"), ("M3", "M4")):
        for rep in range(1, 4):
            raw, smooth = by.get((raw_name, rep)), by.get((smooth_name, rep))
            usable = bool(raw and smooth and raw["valid"] and smooth["valid"])
            r = raw["peak_seam_abs_ref_acc_rad_s2"] if usable else None
            s = smooth["peak_seam_abs_ref_acc_rad_s2"] if usable else None
            reduction = 1.0-s/r if usable and r and math.isfinite(r) and math.isfinite(s) else None
            pairs.append(dict(raw=raw_name, smoothed=smooth_name, repetition=rep,
                raw_peak_rad_s2=r, smoothed_peak_rad_s2=s, reduction_fraction=reduction,
                pass_reduction=bool(reduction is not None and reduction >= MIN_REDUCTION)))
    return pairs


def make_plot(campaign: Path, runs: list[dict]) -> str | None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    by = {(r["condition"], r["repetition"]): r for r in runs}
    if not all((c, 1) in by and by[(c, 1)]["seams"] for c in ("M1", "M2", "M3", "M4")):
        return None
    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    j = C.ARM_JOINTS.index("wrist_3_joint")
    for ax, pair in zip(axes, (("M1", "M2"), ("M3", "M4"))):
        for cond in pair:
            r = by[(cond, 1)]
            rec = json.loads((Path(r["run_dir"]) / "run_record.json").read_text())
            cs = A3.load_cs(Path(r["run_dir"]) / rec["evidence_files"]["controller_state"])
            t0 = r["seams"][0]["reset_sim_s"]
            points = [(t-t0, row[j]) for t, row in zip(cs["t"], cs["ref_a"])
                      if -SEAM_PRE_S <= t-t0 <= SEAM_POST_S]
            if not points:
                plt.close(fig)
                return None
            x, y = zip(*points)
            ax.plot(x, y, label=cond)
        ax.axvline(0.0, color="gray", linestyle="--", linewidth=0.8)
        ax.axvline(S.SPLICE_S, color="gray", linestyle=":", linewidth=0.8)
        ax.set_ylabel("wrist 3 ref acc (rad/s²)")
        ax.legend()
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("simulation time from observed replacement (s)")
    fig.suptitle("CS1/CS2 raw vs quintic splice — rep 1, first seam")
    fig.tight_layout()
    path = campaign / "analysis" / "cs12_raw_vs_smoothed_acceleration.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return str(path)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", type=Path, required=True)
    args = ap.parse_args()
    campaign = args.campaign
    outdir = campaign / "analysis"
    outdir.mkdir(exist_ok=True)
    runs = []
    for rep in range(1, 4):
        for cond in S.CONDITIONS:
            p = campaign / "runs" / f"{cond}_rep{rep}"
            if (p / "run_record.json").exists():
                try:
                    runs.append(analyse_run(p))
                except (KeyError, ValueError, TypeError, OSError, ZeroDivisionError) as exc:
                    runs.append(dict(condition=cond, repetition=rep, run_dir=str(p),
                                     valid=False, aborted=False,
                                     invalid_reasons=[f"analysis error: {exc!r}"],
                                     seams=[], peak_seam_abs_ref_acc_rad_s2=None))
    attach_nominal_deviation(runs)
    pairs = paired_results(runs)
    regression_path = campaign / "production_regression.json"
    regression = json.loads(regression_path.read_text()) if regression_path.exists() else None
    preflight_path = campaign / "preflight" / "preflight_report.json"
    preflight_pass = bool(preflight_path.exists() and
                          json.loads(preflight_path.read_text()).get("verdict") == "PASS")
    verdict = "PASS" if (len(runs) == 15 and all(r["valid"] for r in runs)
                         and all(p["pass_reduction"] for p in pairs)
                         and regression and regression["passed"] and preflight_pass) else "FAIL"
    plot = make_plot(campaign, runs)
    result = dict(verdict=verdict, contract="CS12_SMOOTHING_CONTRACT.md",
                  n_runs=len(runs), n_valid=sum(r["valid"] for r in runs),
                  preflight_pass=preflight_pass, regression=regression,
                  acceptance=dict(min_paired_reduction=MIN_REDUCTION,
                                  max_tracking_rad=MAX_TRACKING_RAD,
                                  max_endpoint_rad=MAX_ENDPOINT_RAD),
                  paired=pairs, runs=runs, comparison_plot=plot)
    C.save_json(outdir / "cs12_results.json", result)
    print(f"CS1/CS2 {verdict}; {result['n_valid']}/{len(runs)} valid runs; "
          f"{sum(p['pass_reduction'] for p in pairs)}/6 paired reductions pass")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
