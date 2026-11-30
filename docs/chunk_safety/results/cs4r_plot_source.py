#!/usr/bin/env python3
"""Rebuild CS4R closeout figures from preserved campaign evidence.

Analysis only: this does not launch ROS or modify campaign evidence.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts/chunk_safety"))
import cs03_analyze as A3  # noqa: E402
import cs3_analyze as A3Z  # noqa: E402
import cs3_filter as F  # noqa: E402
import cs3_geometry as G  # noqa: E402


def read_json(path: Path) -> dict:
    return json.loads(path.read_text())


def run_streams(campaign: Path, case: str, rep: int) -> tuple[dict, dict]:
    folder = campaign / "runs" / f"{case}_rep{rep}"
    record = read_json(folder / "run_record.json")
    files = record["evidence_files"]
    return (A3.load_cs(folder / files["controller_state"]),
            A3.load_js(folder / files["joint_states"]))


def save(fig: plt.Figure, path: Path) -> None:
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)


def acceleration_windows(campaign: Path, result: dict, out: Path) -> None:
    lookup = {(r["case"], r["repetition"]): r for r in result["runs"]}
    fig, axes = plt.subplots(3, 2, figsize=(12, 10), sharex=True, sharey=True)
    colors = plt.cm.tab10.colors
    for rep in range(1, 4):
        for col, case in enumerate(("I0", "I1")):
            ax = axes[rep - 1, col]
            cs, _ = run_streams(campaign, case, rep)
            t = np.asarray(cs["t"], float)
            a = np.asarray(cs["ref_a"], float)
            for seam_index, seam in enumerate(lookup[(case, rep)]["seams"], 1):
                relative = t - seam["reset_sim_s"]
                mask = (relative >= -0.020) & (relative <= 0.300)
                values = np.max(np.abs(a[mask]), axis=1)
                observed = float(np.max(values))
                assert abs(observed - seam["peak_abs_ref_acc_rad_s2"]) < 1e-9
                ax.plot(relative[mask], values, lw=0.9,
                        color=colors[seam_index - 1],
                        label=f"replacement {seam_index}")
            ax.set_title(f"{case} repetition {rep}: peak "
                         f"{lookup[(case, rep)]['peak_seam_abs_ref_acc_rad_s2']:.3f} rad/s²")
            ax.grid(alpha=0.25)
            if col == 0:
                ax.set_ylabel("max |reference acceleration|\nacross six joints (rad/s²)")
            if rep == 3:
                ax.set_xlabel("time from observed replacement reset (s)")
    axes[0, 0].legend(ncol=2, fontsize=8)
    fig.suptitle("CS4R measured controller-reference acceleration, four windows per run")
    fig.tight_layout()
    save(fig, out / "cs4r_measured_acceleration_windows.png")


def paired_reductions(result: dict, offline: dict, out: Path) -> None:
    lookup = {(r["case"], r["repetition"]): r for r in result["runs"]}
    reps = np.arange(1, 4)
    raw = np.array([lookup[("I0", i)]["peak_seam_abs_ref_acc_rad_s2"] for i in reps])
    smooth = np.array([lookup[("I1", i)]["peak_seam_abs_ref_acc_rad_s2"] for i in reps])
    reductions = 1 - smooth / raw
    assert np.allclose(reductions, [p["reduction"] for p in result["pairs"]])
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 4))
    width = 0.35
    ax.bar(reps - width / 2, raw, width, label="I0 raw")
    ax.bar(reps + width / 2, smooth, width, label="I1 smoothed")
    ax.set(xticks=reps, xlabel="paired repetition", ylabel="worst of four sampled windows (rad/s²)")
    ax.legend()
    ax.grid(axis="y", alpha=0.25)
    bx.bar(reps, 100 * reductions, color="#2b8cbe", label="measured")
    bx.axhline(50, color="#c0392b", ls="--", label="50% acceptance gate")
    bx.axhline(100 * offline["I0"]["paired_predicted_reduction"],
               color="#555555", ls=":", label="nominal offline prediction")
    bx.set(xticks=reps, ylim=(0, 105), xlabel="paired repetition", ylabel="reduction (%)")
    bx.legend(fontsize=8)
    bx.grid(axis="y", alpha=0.25)
    fig.suptitle("CS4R paired live acceleration reduction")
    fig.tight_layout()
    save(fig, out / "cs4r_paired_reductions.png")


def accepted_clearance(campaign: Path, result: dict, out: Path) -> None:
    lookup = {(r["case"], r["repetition"]): r for r in result["runs"]}
    model = G.load_model()
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True, sharey=True)
    for ax, case in zip(axes, ("I0", "I1", "I2")):
        for rep in range(1, 4):
            _, js = run_streams(campaign, case, rep)
            pos = np.asarray(js["pos"], float)
            t = np.asarray(js["t"], float)
            assert np.isfinite(pos).all()
            clearance = A3Z._clearances(model, pos, F.CS3_ZONE)
            assert abs(float(np.min(clearance)) -
                       lookup[(case, rep)]["measured_min_clearance_m"]) < 1e-9
            ax.plot(t - t[0], clearance, lw=1.0, label=f"measured rep {rep}")
        bound = lookup[(case, 1)]["accepted_min_certified_clearance_m"]
        ax.axhline(bound, color="#333333", ls=":", label="accepted certified minimum")
        ax.axhline(0.050, color="#c0392b", ls="--", label="50 mm gate")
        ax.set(ylabel="capsule-zone clearance (m)", title=f"{case}: accepted executed path")
        ax.grid(alpha=0.25)
        ax.legend(ncol=3, fontsize=8)
    axes[-1].set_xlabel("run-relative simulator time (s)")
    fig.suptitle("CS4R measured clearance; rejected I2 replacement excluded")
    fig.tight_layout()
    save(fig, out / "cs4r_accepted_trajectory_clearance.png")


def unsafe_and_fallback(campaign: Path, result: dict, offline: dict, out: Path) -> None:
    i2 = offline["I2"]
    active = i2["decisions"][0]["clearance"]["certified_clearance_m"]
    rejected = i2["decisions"][1]["clearance"]["certified_clearance_m"]
    fallback = i2["fallback"]["clearance"]["certified_clearance_m"]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax.bar([0, 1, 2], [active, rejected, fallback],
           color=["#2b8cbe", "#c0392b", "#31a354"])
    ax.axhline(0.050, color="#333333", ls="--", label="50 mm gate")
    ax.axhline(0, color="#777777", lw=0.7)
    ax.set(xticks=[0, 1, 2],
           xticklabels=["published\nactive", "withheld\nsmoothed", "validated\nF1 tail"],
           ylabel="certified clearance (m)", title="I2 decisions (offline certification)")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.25)
    for rep in range(1, 4):
        run = next(r for r in result["runs"] if r["case"] == "I2" and r["repetition"] == rep)
        assert run["published"] == run["wire"] == 1 and run["measured_rest"]["at_rest"]
        _, js = run_streams(campaign, "I2", rep)
        t = np.asarray(js["t"], float)
        vel = np.asarray(js["vel"], float)
        start = run["measured_rest"]["window_begin_sim_s"]
        end = run["measured_rest"]["window_end_sim_s"]
        mask = (t >= start) & (t <= end)
        trace = np.max(np.abs(vel[mask]), axis=1)
        assert abs(float(np.max(trace)) -
                   run["measured_rest"]["max_abs_measured_vel_rad_s"]) < 1e-12
        bx.plot(t[mask] - start, np.maximum(trace, 1e-15), lw=1,
                label=f"F1 rep {rep}")
    bx.axhline(0.001, color="#c0392b", ls="--", label="rest tolerance")
    bx.set(yscale="log", ylim=(1e-15, 1e-2), xlabel="time in trailing 1.5 s window (s)",
           ylabel="max measured |joint velocity| (rad/s)",
           title="Three measured F1 rest windows")
    bx.grid(alpha=0.25)
    bx.legend(fontsize=8)
    fig.suptitle("CS4R unsafe replacement withheld; F1 reached measured rest")
    fig.tight_layout()
    save(fig, out / "cs4r_unsafe_replacement_and_f1.png")


def optimization_comparison(campaign: Path, out: Path) -> None:
    benchmark = read_json(REPO / "docs/chunk_safety/results/cs4r3_paired_benchmark_20261129_221509.json")
    live = read_json(campaign / "candidate_diagnostics.json")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, case in zip(axes, ("I1", "I2_unsafe_smoothed")):
        rows = [r for r in benchmark["rows"] if r["candidate_case"] == case]
        for x, variant, color in ((0, "original", "#999999"),
                                  (1, "optimized", "#2b8cbe")):
            values = [r["wall_processing_s"] for r in rows if r["variant"] == variant]
            ax.scatter(np.full(len(values), x), values, alpha=0.55, color=color,
                       label=f"offline {variant}: n={len(values)}")
            summary = benchmark["summary"][case][variant]["wall_s"]
            ax.plot([x - 0.16, x + 0.16], [summary["median"]] * 2,
                    color="black", lw=2)
        actual = [r["wall_processing_s"] for r in live if r["candidate_case"] == case]
        ax.scatter(np.full(len(actual), 2), actual, marker="D", s=40,
                   color="#31a354", label=f"live preparation: n={len(actual)}")
        ax.axhline(3.0, color="#c0392b", ls="--", label="3.0 s gate")
        ax.set(xticks=[0, 1, 2], xticklabels=["original\noffline", "optimized\noffline", "optimized\nlive"],
               title=case.replace("_", " "), ylabel="per-candidate filter wall time (s)")
        ax.grid(axis="y", alpha=0.25)
        ax.legend(fontsize=7)
    fig.suptitle("CS4R.3 paired offline benchmark and separate CS4R live preparation")
    fig.tight_layout()
    save(fig, out / "cs4r_optimization_performance.png")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("campaign", type=Path)
    args = parser.parse_args()
    campaign = args.campaign.resolve()
    result = read_json(campaign / "analysis/cs4_results.json")
    assert result["verdict"] == "PASS" and len(result["runs"]) == 9
    offline = read_json(campaign / "cs4_offline_gate.json")
    out = REPO / "docs/chunk_safety/plots"
    out.mkdir(exist_ok=True)
    acceleration_windows(campaign, result, out)
    paired_reductions(result, offline, out)
    accepted_clearance(campaign, result, out)
    unsafe_and_fallback(campaign, result, offline, out)
    optimization_comparison(campaign, out)


if __name__ == "__main__":
    main()
