#!/usr/bin/env python3
"""Plot the frozen CS12R pair scores and all replacement-seam peaks."""

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
data = json.loads((HERE / "cs12_results.json").read_text())
pairs = data["paired"]
by_run = {(r["condition"], r["repetition"]): r for r in data["runs"]}
labels = [f"{p['raw']}/{p['smoothed']} r{p['repetition']}" for p in pairs]

fig, ax = plt.subplots(figsize=(10, 4.8))
x = np.arange(len(pairs))
width = 0.36
ax.bar(x - width / 2, [p["raw_peak_rad_s2"] for p in pairs], width,
       label="Raw", color="#c45850")
ax.bar(x + width / 2, [p["smoothed_peak_rad_s2"] for p in pairs], width,
       label="Smoothed", color="#4b86b4")
for i, p in enumerate(pairs):
    ax.text(i, p["raw_peak_rad_s2"] + 0.45,
            f"{100 * p['reduction_fraction']:.2f}%", ha="center", fontsize=8)
ax.set_xticks(x, labels)
ax.set_ylabel("Worst-seam six-joint reference acceleration (rad/s²)")
ax.set_title("CS12R: six frozen paired reductions")
ax.legend()
ax.grid(axis="y", alpha=0.25)
fig.tight_layout()
fig.savefig(HERE / "cs12r_six_pair_reference_acceleration.png", dpi=160)
plt.close(fig)

fig, axes = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
for ax, p in zip(axes.flat, pairs):
    raw = by_run[(p["raw"], p["repetition"])]["seams"]
    smooth = by_run[(p["smoothed"], p["repetition"])]["seams"]
    k = np.arange(1, 5)
    ax.plot(k, [s["peak_abs_ref_acc_rad_s2"] for s in raw],
            "o-", color="#c45850", label="Raw")
    ax.plot(k, [s["peak_abs_ref_acc_rad_s2"] for s in smooth],
            "o-", color="#4b86b4", label="Smoothed")
    ax.set_title(f"{p['raw']}/{p['smoothed']} rep {p['repetition']}")
    ax.set_xticks(k)
    ax.grid(alpha=0.25)
axes[0, 0].legend()
for ax in axes[1]:
    ax.set_xlabel("Replacement chunk index")
for ax in axes[:, 0]:
    ax.set_ylabel("Peak reference acceleration (rad/s²)")
fig.suptitle("CS12R: each observed replacement seam, all six joints")
fig.tight_layout()
fig.savefig(HERE / "cs12r_all_seams_reference_acceleration.png", dpi=160)
plt.close(fig)
