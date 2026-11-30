#!/usr/bin/env python3
"""CS0.3 seam model cross-check: offline, no simulator.

Tests one mechanism claim against the recorded data.

CLAIM (from ros2_controllers 4.40.1 `Trajectory::sample()` /
`interpolate_between_points()`): when a trajectory is replaced, the controller
blends from the state it last COMMANDED, at the time it last commanded it, to
the incoming chunk's first point, using a cubic when both endpoints carry
velocities. The cubic's acceleration at the start of that blend is

    a(0) = 6*dp/dt^2 - (4*v0 + 2*v1)/dt

with `dp = p1 - p0`, `dt` the blend duration, `v0` the last commanded
velocity and `v1` the incoming point's velocity.

WHY IT MATTERS. The two terms are each of order `v/dt` and nearly cancel, so
`a(0)` is an ill-conditioned difference. Its sensitivity to the blend
duration is

    da(0)/d(dt) = -12*dp/dt^3 + (4*v0 + 2*v1)/dt^2

which at dt ~ 0.052 s is of order 10^2 rad/s^3 -- so ONE control period
(2 ms) of variation in when the chunk is adopted moves the seam acceleration
by order 0.2-0.4 rad/s^2, several times the reference's own peak
acceleration, with no disagreement between chunks at all. That is the
candidate explanation for A1's seam-to-seam variability.

This script reconstructs `a(0)` for every seam of every recorded run from
the published chunk and the recorded reference stream, and compares it with
what the controller actually published. Agreement promotes the claim from
hypothesis to a conclusion tested against data; disagreement is reported as
disagreement.

    python3 scripts/chunk_safety/cs03_seam_model.py --campaign evidence/cs03_campaign_<ts>
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_analyze as A
import cs03_common as C

N = len(C.ARM_JOINTS)


def cubic_initial_acceleration(p0: float, v0: float, p1: float, v1: float,
                               dt: float) -> float:
    """a(0) of the cubic Hermite through (p0,v0) at t=0 and (p1,v1) at t=dt."""
    return 6.0 * (p1 - p0) / dt ** 2 - (4.0 * v0 + 2.0 * v1) / dt


def cubic_final_acceleration(p0: float, v0: float, p1: float, v1: float,
                             dt: float) -> float:
    return -6.0 * (p1 - p0) / dt ** 2 + (2.0 * v0 + 4.0 * v1) / dt


def model_run(run_dir: Path, joint: str = "wrist_3_joint") -> dict:
    record = json.loads((run_dir / "run_record.json").read_text())
    files = record.get("evidence_files")
    if not files:
        return dict(run_dir=str(run_dir), usable=False, reason="no evidence files")
    cs = A.load_cs(run_dir / files["controller_state"])
    pub = json.loads((run_dir / files["published_commands"]).read_text())
    chunks = [c for c in pub["chunks"] if c["chunk_index"] >= 1]
    if not chunks:
        return dict(run_dir=str(run_dir), condition=record["condition"],
                    repetition=record["repetition"], usable=False,
                    reason="no replacement chunks (A0 has no seam)")

    ji = C.ARM_JOINTS.index(joint)
    t = cs["t"]
    tfs = cs["ref_tfs"]
    pos = A.column(cs["ref_p"], ji)
    vel = A.column(cs["ref_v"], ji)
    acc = A.column(cs["ref_a"], ji)

    seams = []
    for ch in chunks:
        S = ch["publish_sim_s"]
        lo, hi = S - C.SEAM_WINDOW_PRE_S, S + C.SEAM_WINDOW_POST_S
        idx = [i for i, ti in enumerate(t) if lo <= ti <= hi]
        m = None
        for j in idx:
            if j > 0 and tfs[j] is not None and tfs[j - 1] is not None \
                    and tfs[j] < tfs[j - 1] - 1e-9:
                m = j
                break
        if m is None or m < 1:
            seams.append(dict(chunk_index=ch["chunk_index"], usable=False,
                              reason="no time_from_start reset found"))
            continue

        # The controller's "before" state is what it last COMMANDED, one
        # control cycle before the adoption sample. The recorded reference at
        # sample m-1 is that commanded state.
        t_b, p_b, v_b = t[m - 1], pos[m - 1], vel[m - 1]
        p_1 = ch["points"][0]["positions"][ji]
        v_1 = ch["points"][0]["velocities"][ji]
        # The incoming trajectory's time base is the first sample at which it
        # is sampled, i.e. the adoption sample; its first point is one chunk
        # sample step after that.
        t_1 = t[m] + ch["points"][0]["time_from_start_s"]
        dt = t_1 - t_b
        a_pred_entry = cubic_initial_acceleration(p_b, v_b, p_1, v_1, dt)
        a_pred_exit = cubic_final_acceleration(p_b, v_b, p_1, v_1, dt)
        a_obs_entry = acc[m]
        # observed acceleration at the last sample inside the blend
        inside = [j for j in range(m, len(t)) if t[j] <= t_1]
        a_obs_exit = acc[inside[-1]] if inside else float("nan")
        dadt = (-12.0 * (p_1 - p_b) / dt ** 3
                + (4.0 * v_b + 2.0 * v_1) / dt ** 2)
        seams.append(dict(
            chunk_index=ch["chunk_index"], usable=True,
            adoption_sim_s=t[m], publish_sim_s=S,
            adoption_latency_s=t[m] - S,
            blend_duration_s=dt,
            p_before=p_b, v_before=v_b, p_first=p_1, v_first=v_1,
            a_entry_predicted=a_pred_entry, a_entry_observed=a_obs_entry,
            a_entry_abs_error=abs(a_pred_entry - a_obs_entry),
            a_exit_predicted=a_pred_exit, a_exit_observed=a_obs_exit,
            a_exit_abs_error=abs(a_pred_exit - a_obs_exit),
            sensitivity_da_per_ddt_rad_s3=dadt,
            acc_change_per_control_period_rad_s2=abs(dadt) * C.CONTROL_PERIOD_S,
        ))
    good = [s for s in seams if s.get("usable")]
    return dict(run_dir=str(run_dir), condition=record["condition"],
                repetition=record["repetition"], joint=joint, usable=bool(good),
                seams=seams,
                entry_abs_error_max=max((s["a_entry_abs_error"] for s in good),
                                        default=float("nan")),
                entry_abs_error_mean=(statistics.fmean(
                    [s["a_entry_abs_error"] for s in good]) if good else float("nan")),
                exit_abs_error_max=max((s["a_exit_abs_error"] for s in good),
                                       default=float("nan")),
                observed_entry_abs_max=max((abs(s["a_entry_observed"]) for s in good),
                                           default=float("nan")),
                sensitivity_per_control_period_max=max(
                    (s["acc_change_per_control_period_rad_s2"] for s in good),
                    default=float("nan")))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--joint", default="wrist_3_joint")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    campaign = Path(args.campaign)
    out_dir = Path(args.out) if args.out else campaign / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    results = [model_run(p.parent, args.joint)
               for p in sorted(campaign.rglob("run_record.json"))]
    results.sort(key=lambda r: (r.get("condition", ""), r.get("repetition", 0)))
    usable = [r for r in results if r.get("usable")]

    by_cond = {}
    for cond in C.CONDITIONS:
        rs = [r for r in usable if r.get("condition") == cond]
        if not rs:
            continue
        seams = [s for r in rs for s in r["seams"] if s.get("usable")]
        by_cond[cond] = dict(
            runs=len(rs), seams=len(seams),
            entry_abs_error_max=max(s["a_entry_abs_error"] for s in seams),
            entry_abs_error_mean=statistics.fmean(
                [s["a_entry_abs_error"] for s in seams]),
            observed_entry_abs_max=max(abs(s["a_entry_observed"]) for s in seams),
            predicted_entry_abs_max=max(abs(s["a_entry_predicted"]) for s in seams),
            relative_error_max=max(
                s["a_entry_abs_error"] / max(abs(s["a_entry_observed"]), 1e-9)
                for s in seams),
            blend_duration_min_s=min(s["blend_duration_s"] for s in seams),
            blend_duration_max_s=max(s["blend_duration_s"] for s in seams),
            sensitivity_per_control_period_max=max(
                s["acc_change_per_control_period_rad_s2"] for s in seams),
            sensitivity_per_control_period_median=statistics.median(
                [s["acc_change_per_control_period_rad_s2"] for s in seams]))

    C.save_json(out_dir / "cs03_seam_model.json",
                dict(joint=args.joint, per_run=results, per_condition=by_cond))
    print(f"Seam model cross-check ({args.joint}) -> "
          f"{out_dir / 'cs03_seam_model.json'}\n")
    print(f"{'cond':5} {'seams':>6} {'obs |a0| max':>13} {'pred |a0| max':>14} "
          f"{'abs err max':>12} {'rel err max':>12} {'d a0 per 2 ms':>14}")
    for cond, e in by_cond.items():
        print(f"{cond:5} {e['seams']:>6} {e['observed_entry_abs_max']:>13.4f} "
              f"{e['predicted_entry_abs_max']:>14.4f} {e['entry_abs_error_max']:>12.5f} "
              f"{e['relative_error_max']:>12.2%} "
              f"{e['sensitivity_per_control_period_max']:>14.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
