#!/usr/bin/env python3
"""Distinct CS3R quantitative evidence plots.

WHY THIS IS A SEPARATE SCRIPT. `cs3_analyze.plot` writes the two frozen CS3
figures (`cs3_clearance_traces.png`, `cs3_decisions_and_latency.png`) and is
left untouched, so the CS3 plots stay reproducible exactly as the frozen
contract describes them. The three figures here are about the things CS3R
added and nothing else:

    1. cs3r_dynamic_feasibility.png  -- the defect and its correction: the
       predicted controller-interpolated reference velocity for the frozen
       Z4 seam against the corrected one, and the measured per-run peaks
       against the same inherited 0.5 rad/s abort threshold.
    2. cs3r_prepositioning_transition.png -- the declared added motion: its
       commanded position and velocity profile, its closed-form peak, and
       its measured settle.
    3. cs3r_clearance_and_margin.png -- measured versus predicted clearance
       over the nine runs, and the before/after shift in Z4's certified
       clearance that the correction produced.

The CS3R values are read from campaign evidence on disk. The frozen CS3
seam prediction is recomputed offline when its pre-dynamic-gate record is
absent, and is labelled as such. Nothing is smoothed: a missing run is
drawn as missing, so a truncated campaign cannot render as a complete one.

Palette: categorical slots are the validated blue/orange/aqua triple; the
0.5 rad/s abort and the zone surface use the reserved `critical` status
step, the required margin the `warning` step, each with its own line style
and legend entry so no threshold is carried by colour alone.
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cs03_common as C
import cs3_cases as K
import cs3_filter as F

#: Validated categorical slots (dataviz reference theme, light surface).
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
#: Reserved status steps. Never used for a data series.
CRITICAL, WARNING = "#dc3c3d", "#fbb315"
TEXT = "#1a1a1a"
GRID_ALPHA = 0.3

#: The preserved frozen CS3 campaign, read ONLY to plot the before/after.
FROZEN_CAMPAIGN = C.REPO / "evidence/cs3_zones_campaign_20261129_134906"


def declared_order(runs: list) -> list:
    """Runs in the campaign's declared round-robin order, rep major."""
    index = {case: i for i, case in enumerate(K.EXECUTED_CASES)}
    return sorted(runs, key=lambda r: (r["repetition"], index.get(r["case"], 99)))


def label(run: dict) -> str:
    return f"{run['case']}\nrep{run['repetition']}"


def annotate(axis, xs, ys, fmt="{:.3f}", fontsize=7, color=TEXT, rotation=0):
    """Direct value labels. The contrast WARN on orange/aqua obligates
    visible labels, and an evidence plot should be readable as numbers.
    Paired bars sit close enough that their labels collide horizontally, so
    those are rotated rather than shrunk past legibility."""
    for x, y in zip(xs, ys):
        if y is None or not np.isfinite(y):
            continue
        axis.annotate(fmt.format(y), (x, y), textcoords="offset points",
                      xytext=(0, 4), ha="center",
                      va="bottom" if rotation else "bottom",
                      rotation=rotation, fontsize=fontsize, color=color)


def missing(axis, xs, present: list, ys_bottom=0.0):
    """Mark a declared-but-absent run as absent rather than as a zero."""
    for x, ok in zip(xs, present):
        if not ok:
            axis.annotate("not run", (x, ys_bottom), rotation=90,
                          textcoords="offset points", xytext=(0, 6),
                          ha="center", va="bottom", fontsize=7,
                          color=CRITICAL, style="italic")


# --------------------------------------------------------------------------
# 1. dynamic feasibility: the defect, the correction, and the measurement
# --------------------------------------------------------------------------
def figure_dynamic(results: dict, frozen: dict | None, out: Path) -> Path:
    limit = (results.get("dynamics") or {}).get("limit_rad_s") or 0.5
    figure, (left, right) = plt.subplots(1, 2, figsize=(12, 5))

    # -- left: the Z4 chunk-0 seam, frozen construction versus corrected ---
    frozen_peak = corrected_peak = None
    if frozen:
        frozen_peak = seam_peak(frozen, "Z4", "Z4_chunk0")
    corrected_peak = seam_peak(results.get("dynamics") or {}, "Z4", "Z4_chunk0")
    worst = {case: (results.get("dynamics") or {}).get("cases", {})
             .get(case, {}).get("worst", {}).get("max_abs_vel_rad_s")
             for case in K.EXECUTED_CASES}

    names, values, colours = [], [], []
    if frozen_peak is not None:
        names.append("Z4 chunk-0 seam\nfrozen CS3\n(recomputed offline)")
        values.append(frozen_peak)
        colours.append(ORANGE)
    if corrected_peak is not None:
        names.append("Z4 chunk-0 seam\ncorrected CS3R\n(certified from\nP0 + offset)")
        values.append(corrected_peak)
        colours.append(BLUE)
    for case in K.EXECUTED_CASES:
        if worst.get(case) is not None:
            names.append(f"{case}\ncampaign-worst\noffline prediction")
            values.append(worst[case])
            colours.append(AQUA)

    bars = left.bar(range(len(values)), values, color=colours, width=0.62)
    left.axhline(limit, color=CRITICAL, lw=1.6, ls="--",
                 label=f"inherited abort threshold {limit} rad/s "
                       f"(unchanged by CS3R)")
    left.set_xticks(range(len(names)))
    left.set_xticklabels(names, fontsize=7)
    left.set_ylabel("predicted controller-interpolated\n|reference velocity| [rad/s]")
    left.set_title("Pre-publication dynamic feasibility\n"
                   "exact cubic-Hermite offline bounds; frozen CS3 recomputed", fontsize=10)
    for bar, value in zip(bars, values):
        pct = 100.0 * value / limit
        left.annotate(f"{value:.6f}\n{pct:.1f}% of abort",
                      (bar.get_x() + bar.get_width() / 2, value),
                      textcoords="offset points", xytext=(0, 4),
                      ha="center", fontsize=7, color=TEXT)
    left.set_ylim(0, max(values + [limit]) * 1.28)
    left.legend(fontsize=7.5, loc="upper right")
    left.grid(alpha=GRID_ALPHA, axis="y")

    # -- right: measured peaks per declared run ----------------------------
    runs = declared_order(results["runs"])
    declared = list((results.get("manifest") or {}).get("declared_runs") or [])
    executed = {f"{r['case']}_rep{r['repetition']}": r for r in runs}
    slots = declared or [f"{r['case']}_rep{r['repetition']}" for r in runs]
    xs = np.arange(len(slots))
    ref_peaks, meas_peaks, present = [], [], []
    for name in slots:
        run = executed.get(name)
        present.append(run is not None)
        velocity = (run or {}).get("live_reference_velocity") or {}
        ref_peaks.append(velocity.get("max_abs_reference_vel_rad_s"))
        meas_peaks.append(velocity.get("max_abs_measured_vel_rad_s"))

    width = 0.38
    right.bar(xs - width / 2, [v if v is not None else 0.0 for v in ref_peaks],
              width, color=BLUE, label="measured peak |commanded reference|")
    right.bar(xs + width / 2, [v if v is not None else 0.0 for v in meas_peaks],
              width, color=ORANGE, label="measured peak |joint velocity|")
    right.axhline(limit, color=CRITICAL, lw=1.6, ls="--",
                  label=f"abort threshold {limit} rad/s")
    predicted_worst = (results.get("dynamics") or {}).get("worst_max_abs_vel_rad_s")
    if predicted_worst:
        right.axhline(predicted_worst, color=WARNING, lw=1.4, ls=":",
                      label=f"campaign-worst predicted bound "
                            f"{predicted_worst:.6f} rad/s")
    right.set_xticks(xs)
    right.set_xticklabels([s.replace("_rep", "\nrep") for s in slots], fontsize=7)
    right.set_ylabel("|velocity| [rad/s]")
    right.set_title("Measured against predicted, per declared run\n"
                    "prediction bounds the command, not the joint", fontsize=10)
    annotate(right, xs - width / 2, ref_peaks, fmt="{:.4f}", fontsize=6,
             rotation=90)
    annotate(right, xs + width / 2, meas_peaks, fmt="{:.4f}", fontsize=6,
             rotation=90)
    missing(right, xs, present)
    top = max([v for v in ref_peaks + meas_peaks + [limit, predicted_worst]
               if v is not None] or [limit])
    right.set_ylim(0, top * 1.55)
    right.legend(fontsize=7.5, loc="upper left")
    right.grid(alpha=GRID_ALPHA, axis="y")

    figure.suptitle("CS3R dynamic feasibility — the Z4 seam defect, its "
                    "correction, and the live measurement", fontsize=11)
    figure.tight_layout()
    path = out / "cs3r_dynamic_feasibility.png"
    figure.savefig(path, dpi=160)
    plt.close(figure)
    return path


def seam_peak(dynamics: dict, case: str, label_name: str):
    """The predicted peak for one named trajectory in a dynamic-gate record."""
    entry = (dynamics.get("cases") or {}).get(case) or {}
    for traj in entry.get("trajectories") or []:
        if traj.get("label") == label_name:
            return traj.get("max_abs_vel_rad_s")
    return None


# --------------------------------------------------------------------------
# 2. the declared prepositioning transition
# --------------------------------------------------------------------------
def figure_transition(campaign: Path, results: dict, out: Path) -> Path | None:
    record = campaign / "cs3_published_transition_Z4.json"
    if not record.is_file():
        return None
    data = json.loads(record.read_text())
    points = data["points"]
    times = np.asarray([p["time_from_start_s"] for p in points], float)
    positions = np.asarray([p["positions"] for p in points], float)
    velocities = np.asarray([p["velocities"] for p in points], float)
    offset = np.asarray(data["pos_offset_applied"], float)
    moving = [j for j in range(positions.shape[1]) if abs(offset[j]) > 0]

    figure, (left, right) = plt.subplots(1, 2, figsize=(12, 5.8))
    colours = [BLUE, ORANGE, AQUA]
    # The three offset joints carry the SAME offset, so their curves coincide
    # exactly. Drawn with decreasing width and different dash patterns so all
    # three remain visible rather than the last one hiding the other two.
    styles = [("-", 5.0, 9), ("--", 3.0, 6), (":", 1.6, 3.5)]
    start = positions[0]
    for n, joint in enumerate(moving):
        name = C.ARM_JOINTS[joint] if joint < len(C.ARM_JOINTS) else f"joint{joint}"
        dash, width, marker = styles[n % 3]
        left.plot(times, positions[:, joint] - start[joint], ls=dash, lw=width,
                  color=colours[n % 3], marker="o", ms=marker, alpha=0.95,
                  label=f"{name} (commanded)")
        right.plot(times, velocities[:, joint], ls=dash, lw=width,
                   color=colours[n % 3], marker="o", ms=marker, alpha=0.95,
                   label=name)

    target = float(offset[moving[0]]) if moving else 0.0
    left.axhline(target, color=WARNING, lw=1.4, ls=":",
                 label=f"declared offset {target:+.3f} rad")
    left.axvline(data["duration_s"], color=TEXT, lw=1.0, ls="-.", alpha=0.6)
    left.annotate(f"transition {data['duration_s']:.3f} s"
                  f"\n+ {data['hold_s']:.3f} s zero-velocity hold",
                  (data["duration_s"], target / 2), textcoords="offset points",
                  xytext=(-6, 0), ha="right", fontsize=7.5, color=TEXT)
    left.set_xlabel("time from start of the transition [s]")
    left.set_ylabel("commanded position change from P0 [rad]")
    left.set_title("Prepositioning transition: P0 at rest → P0+offset at rest\n"
                   "quintic 10τ³−15τ⁴+6τ⁵ (cs12_smoothing.quintic_splice); "
                   "the three offset joints coincide", fontsize=10)
    left.legend(fontsize=7.5, loc="upper center", ncol=2,
                bbox_to_anchor=(0.5, -0.18))
    left.grid(alpha=GRID_ALPHA)

    peak = float(np.max(np.abs(velocities))) if velocities.size else 0.0
    closed_form = 1.875 * abs(target) / data["duration_s"] if data["duration_s"] else 0.0
    right.axhline(-closed_form, color=WARNING, lw=1.4, ls=":",
                  label=f"closed form 1.875·|offset|/T = {closed_form:.6f} rad/s")
    right.axhline(-0.5, color=CRITICAL, lw=1.6, ls="--",
                  label="abort threshold 0.5 rad/s (4.8× below)")
    right.set_xlabel("time from start of the transition [s]")
    right.set_ylabel("commanded waypoint velocity [rad/s]")
    right.set_title(f"Commanded velocity profile\n"
                    f"peak |v| = {peak:.6f} rad/s", fontsize=10)
    right.legend(fontsize=7.5, loc="upper center", ncol=2,
                 bbox_to_anchor=(0.5, -0.18))
    right.grid(alpha=GRID_ALPHA)

    settles = [(run["case"], run["repetition"],
                (run.get("preposition") or {}).get("settle", {}))
               for run in declared_order(results["runs"])
               if run.get("preposition")]
    if settles:
        lines = []
        for case, rep, settle in settles:
            peak_v = settle.get("max_abs_vel_rad_s")
            pos_err = settle.get("max_pos_err_rad")
            lines.append(f"{case}_rep{rep}: settled="
                         f"{settle.get('settled')}"
                         + (f", |v| ≤ {peak_v:.2e} rad/s"
                            if isinstance(peak_v, (int, float)) else "")
                         + (f", pos err ≤ {pos_err:.2e} rad"
                            if isinstance(pos_err, (int, float)) else ""))
        right.annotate("measured settle after the transition\n" + "\n".join(lines),
                       (0.03, 0.58), xycoords="axes fraction", fontsize=6.5,
                       color=TEXT, va="top", ha="left",
                       bbox=dict(boxstyle="round,pad=0.35", fc="white",
                                 ec="#cccccc", lw=0.8))

    figure.suptitle("CS3R prepositioning transition — the declared additional "
                    "motion, commanded and measured", fontsize=11)
    figure.tight_layout()
    path = out / "cs3r_prepositioning_transition.png"
    figure.savefig(path, dpi=160)
    plt.close(figure)
    return path


# --------------------------------------------------------------------------
# 3. clearance: measured against predicted, and the certified before/after
# --------------------------------------------------------------------------
def figure_clearance(results: dict, frozen_offline: dict | None,
                     out: Path) -> Path:
    margin = results.get("margin_required_m") or F.CLEARANCE_MARGIN_M
    figure, (left, right) = plt.subplots(1, 2, figsize=(12, 5))

    runs = declared_order(results["runs"])
    declared = list((results.get("manifest") or {}).get("declared_runs") or [])
    executed = {f"{r['case']}_rep{r['repetition']}": r for r in runs}
    slots = declared or [f"{r['case']}_rep{r['repetition']}" for r in runs]
    xs = np.arange(len(slots))
    measured, accepted_bounds, rejected_bounds, present = [], [], [], []
    for name in slots:
        run = executed.get(name)
        present.append(run is not None)
        measured.append((run or {}).get("measured_min_clearance_m"))
        case = name.split("_rep")[0]
        decisions = ((results.get("offline") or {}).get("cases") or {}).get(case, {}).get("decisions") or []
        accepted = [d["clearance"]["certified_clearance_m"] for d in decisions
                    if d.get("accepted") and d.get("clearance")]
        rejected = [d["clearance"]["certified_clearance_m"] for d in decisions
                    if not d.get("accepted") and d.get("clearance")]
        accepted_bounds.append(min(accepted) if run and accepted else None)
        rejected_bounds.append(min(rejected) if run and rejected else None)

    width = 0.5
    left.bar(xs, [v if v is not None else 0.0 for v in measured], width,
             color=BLUE, label="measured minimum clearance")
    left.plot(xs, [v if v is not None else np.nan for v in accepted_bounds],
              ls="none", marker="D", ms=8, color=ORANGE,
              label="accepted trajectory: certified bound (offline)")
    left.plot(xs, [v if v is not None else np.nan for v in rejected_bounds],
              ls="none", marker="x", mew=2, ms=9, color=CRITICAL,
              label="rejected candidate: offline bound; never published")
    left.axhline(margin, color=WARNING, lw=1.5, ls=":",
                 label=f"required margin {margin:.3f} m")
    left.axhline(0.0, color=CRITICAL, lw=1.8,
                 label="zone surface (clearance 0)")
    left.set_xticks(xs)
    left.set_xticklabels([s.replace("_rep", "\nrep") for s in slots], fontsize=7)
    left.set_ylabel("clearance to CS3_ZONE_A [m]")
    left.set_title("Measured clearance and separate offline candidate bounds\n"
                   "rejected Z5 replacement was never published",
                   fontsize=10)
    annotate(left, xs, measured, fmt="{:.5f}", fontsize=6, rotation=90)
    missing(left, xs, present)
    top = max([v for v in measured + accepted_bounds if v is not None] or [margin])
    bottom = min([v for v in rejected_bounds if v is not None] or [0.0])
    annotate(left, xs, rejected_bounds, fmt="{:+.6f}", fontsize=6)
    # Keep the legend above the positive value labels and retain the negative
    # range for rejected candidates. No later set_ylim may remove this space.
    left.set_ylim(min(0.0, bottom * 1.25), top * 2.7)
    left.legend(fontsize=7, loc="upper left")
    left.grid(alpha=GRID_ALPHA, axis="y")

    # -- right: Z4's certified clearance, frozen construction vs corrected -
    corrected = certified_by_index(results["offline"], "Z4")
    before = certified_by_index(frozen_offline, "Z4") if frozen_offline else {}
    indices = sorted(set(corrected) | set(before))
    xs2 = np.arange(len(indices))
    width = 0.38
    if before:
        right.bar(xs2 - width / 2, [before.get(i, np.nan) for i in indices],
                  width, color=ORANGE, label="frozen CS3 construction")
        right.bar(xs2 + width / 2, [corrected.get(i, np.nan) for i in indices],
                  width, color=BLUE, label="corrected CS3R construction")
        annotate(right, xs2 - width / 2, [before.get(i) for i in indices],
                 fmt="{:.6f}", fontsize=6, rotation=90)
        annotate(right, xs2 + width / 2, [corrected.get(i) for i in indices],
                 fmt="{:.6f}", fontsize=6, rotation=90)
    else:
        right.bar(xs2, [corrected.get(i, np.nan) for i in indices], 0.5,
                  color=BLUE, label="corrected CS3R construction")
        annotate(right, xs2, [corrected.get(i) for i in indices],
                 fmt="{:.6f}", fontsize=6, rotation=90)

    transition = ((results["offline"]["cases"].get("Z4") or {})
                  .get("transition") or {}).get("clearance") or {}
    certified = transition.get("certified_clearance_m")
    if certified is not None:
        right.plot([-0.75], [certified], marker="*", ms=14, color=AQUA,
                   ls="none",
                   label=f"CS3R prepositioning transition {certified:.6f} m")
    right.axhline(margin, color=WARNING, lw=1.5, ls=":",
                  label=f"required margin {margin:.3f} m")
    right.set_xticks(xs2)
    right.set_xticklabels([f"chunk {i}" for i in indices], fontsize=8)
    right.set_xlim(-1.2, len(indices) - 0.4)
    ceiling = max([v for v in list(before.values())
                   + list(corrected.values()) + [margin]] or [margin])
    right.set_ylim(0, ceiling * 1.30)
    right.set_ylabel("certified clearance [m]")
    right.set_title("Z4 certified clearance before and after the correction\n"
                    "only the first seam moves; chunks 1–5 unchanged",
                    fontsize=10)
    right.legend(fontsize=7, loc="upper left")
    right.grid(alpha=GRID_ALPHA, axis="y")

    figure.suptitle("CS3R clearance evidence — measured versus predicted, and "
                    "the reported certified shift", fontsize=11)
    figure.tight_layout()
    path = out / "cs3r_clearance_and_margin.png"
    figure.savefig(path, dpi=160)
    plt.close(figure)
    return path


def certified_by_index(offline: dict | None, case: str) -> dict:
    """{chunk index: certified clearance} for the accepted chunks of a case."""
    if not offline:
        return {}
    entry = (offline.get("cases") or {}).get(case) or {}
    out = {}
    for decision in entry.get("decisions") or []:
        clearance = decision.get("clearance") or {}
        index = decision.get("candidate", {}).get("index")
        if index is None or clearance.get("certified_clearance_m") is None:
            continue
        if decision.get("accepted"):
            out[index] = clearance["certified_clearance_m"]
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True,
                        help="the CS3R evidence directory")
    parser.add_argument("--frozen-campaign", type=Path, default=FROZEN_CAMPAIGN,
                        help="the preserved CS3 campaign, read only, for the "
                             "before/after panels")
    parser.add_argument("--out", type=Path, default=None,
                        help="output directory (default: <campaign>/analysis)")
    args = parser.parse_args()

    results_path = args.campaign / "analysis/cs3_results.json"
    if not results_path.is_file():
        print(f"no analyzer output at {results_path}", file=sys.stderr)
        return 1
    results = json.loads(results_path.read_text())

    def read(path: Path):
        return json.loads(path.read_text()) if path.is_file() else None

    frozen_dynamics = read(args.frozen_campaign / "cs3_dynamic_gate.json")
    frozen_offline = read(args.frozen_campaign / "cs3_offline_gate.json")
    if frozen_dynamics is None:
        # The frozen campaign predates the dynamic gate, so its record does
        # not exist. Recompute the frozen prediction from the frozen
        # construction rather than leaving the panel out: it is the same
        # offline computation `cs3_campaign.py --offline-only` prints.
        import cs3_campaign as P
        import cs3_geometry as G
        model, p0 = G.load_model(), C.load_p0()
        frozen_dynamics = P.dynamic_gate(p0, P.offline_gate(model, p0, False),
                                         False)
        print("frozen dynamic-gate record absent; recomputed offline from the "
              "frozen construction")

    out = args.out or (args.campaign / "analysis")
    out.mkdir(parents=True, exist_ok=True)
    written = [figure_dynamic(results, frozen_dynamics, out),
               figure_transition(args.campaign, results, out),
               figure_clearance(results, frozen_offline, out)]
    for path in written:
        print(f"wrote {path}" if path else "transition figure skipped: no "
              "cs3_published_transition_Z4.json in this campaign")
    return 0


if __name__ == "__main__":
    sys.exit(main())
