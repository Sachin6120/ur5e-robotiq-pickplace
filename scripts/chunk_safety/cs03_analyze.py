#!/usr/bin/env python3
"""CS0.3 analysis: identical processing for all five conditions.

Offline. Reads only what cs03_run_condition.py recorded. No simulator, no
network. Re-runnable on preserved evidence.

Every metric below is computed by the same code path for A0..A4 with the same
windows, the same sampling and the same derivative estimator, so a difference
between conditions is a difference in the data and not in the processing.

Reported per run:
  * peak and RMS reference acceleration -- from the controller's own
    reference.accelerations, plus a numerical cross-check
  * peak and RMS reference jerk -- RECONSTRUCTED (central difference)
  * peak measured acceleration and jerk -- RECONSTRUCTED from measured
    velocity, judged against the per-run quiescent noise floor
  * max |delta a_ref| between consecutive 500 Hz samples -- the
    sampling-rate-independent discontinuity measure
  * seam-local vs away-from-seam statistics
  * maximum joint tracking error
  * actual command publication frequency and jitter
  * missing / invalid samples
  * abort status and every validity criterion
  * seam alignment and replacement verification

Usage:
    python3 scripts/chunk_safety/cs03_analyze.py --campaign evidence/cs03_campaign_<ts>
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_common as C

N = len(C.ARM_JOINTS)

# A seam counts as discontinuity-detectable when its largest
# consecutive-sample reference acceleration step exceeds this multiple of
# the same run's away-from-seam step baseline.
DETECTABLE_STEP_FACTOR = 10.0


# --------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------

def _f(cell: str):
    """CSV cell -> float, or None for an EMPTY cell.

    An empty cell means the controller published an EMPTY array. It is
    returned as None and propagated as missing data. It is never 0.0.
    """
    if cell is None or cell == "":
        return None
    return float(cell)


def load_cs(path: Path) -> dict:
    t, ref_p, ref_v, ref_a, fb_p, fb_v, err_p, err_v, out_p = [], [], [], [], [], [], [], [], []
    lengths = []
    wall = []
    ref_tfs, fb_tfs = [], []
    with path.open() as fh:
        for row in csv.DictReader(fh):
            t.append(float(row["sim_time_s"]))
            wall.append(float(row["wall_monotonic_s"]))
            ref_tfs.append(_f(row.get("ref_time_from_start_s", "")))
            fb_tfs.append(_f(row.get("fb_time_from_start_s", "")))
            ref_p.append([_f(row[f"ref_pos_{j}"]) for j in C.ARM_JOINTS])
            ref_v.append([_f(row[f"ref_vel_{j}"]) for j in C.ARM_JOINTS])
            ref_a.append([_f(row[f"ref_acc_{j}"]) for j in C.ARM_JOINTS])
            fb_p.append([_f(row[f"fb_pos_{j}"]) for j in C.ARM_JOINTS])
            fb_v.append([_f(row[f"fb_vel_{j}"]) for j in C.ARM_JOINTS])
            err_p.append([_f(row[f"err_pos_{j}"]) for j in C.ARM_JOINTS])
            err_v.append([_f(row[f"err_vel_{j}"]) for j in C.ARM_JOINTS])
            out_p.append([_f(row[f"out_pos_{j}"]) for j in C.ARM_JOINTS])
            lengths.append({k: int(row[k]) for k in row if k.startswith("len_")})
    return dict(t=t, wall=wall, ref_tfs=ref_tfs, fb_tfs=fb_tfs,
                ref_p=ref_p, ref_v=ref_v, ref_a=ref_a,
                fb_p=fb_p, fb_v=fb_v, err_p=err_p, err_v=err_v, out_p=out_p,
                lengths=lengths)


def load_js(path: Path) -> dict:
    t, pos, vel, wall = [], [], [], []
    with path.open() as fh:
        for row in csv.DictReader(fh):
            t.append(float(row["sim_time_s"]))
            wall.append(float(row["wall_monotonic_s"]))
            pos.append([_f(row[f"meas_pos_{j}"]) for j in C.ARM_JOINTS])
            vel.append([_f(row[f"meas_vel_{j}"]) for j in C.ARM_JOINTS])
    return dict(t=t, wall=wall, pos=pos, vel=vel)


def column(mat: list[list], i: int) -> list:
    return [row[i] for row in mat]


def finite(vals) -> list[float]:
    return [v for v in vals if v is not None and not C._isnan(v)]


# --------------------------------------------------------------------------
# Window helpers
# --------------------------------------------------------------------------

def seam_windows(seam_times: list[float]) -> list[tuple[float, float]]:
    return [(s - C.SEAM_WINDOW_PRE_S, s + C.SEAM_WINDOW_POST_S) for s in seam_times]


def in_any(t: float, windows) -> bool:
    return any(a <= t <= b for a, b in windows)


def split_indices(t: list[float], seam_times: list[float]) -> tuple[list[int], list[int]]:
    win = seam_windows(seam_times)
    seam_idx = [i for i, ti in enumerate(t) if in_any(ti, win)]
    away_idx = [i for i, ti in enumerate(t) if not in_any(ti, win)]
    return seam_idx, away_idx


def subset(vals: list, idx: list[int]) -> list:
    return [vals[i] for i in idx]


# --------------------------------------------------------------------------
# Per-run metrics
# --------------------------------------------------------------------------

def analyse_run(run_dir: Path) -> dict:
    record = json.loads((run_dir / "run_record.json").read_text())
    cond = record["condition"]
    out: dict = dict(condition=cond, repetition=record["repetition"],
                     run_dir=str(run_dir), aborted=record.get("aborted", False),
                     abort_reason=record.get("abort_reason"),
                     invalid_reasons=list(record.get("invalid_reasons", [])))
    files = record.get("evidence_files")
    if not files:
        out["valid"] = False
        out["invalid_reasons"].append("run produced no evidence files")
        return out

    cs = load_cs(run_dir / files["controller_state"])
    js = load_js(run_dir / files["joint_states"])
    q_js = load_js(run_dir / files["quiescent_joint_states"])
    published = json.loads((run_dir / files["published_commands"]).read_text())
    loopback = json.loads((run_dir / files["loopback"]).read_text())["messages"]

    if len(cs["t"]) < 10 or len(js["t"]) < 10:
        out["valid"] = False
        out["invalid_reasons"].append("fewer than 10 samples recorded")
        return out

    t0 = published["t0_sim_s"]
    chunks = [c for c in published["chunks"] if c["chunk_index"] >= 0]
    seam_publish_times = [c["publish_sim_s"] for c in chunks if c["chunk_index"] >= 1]

    # ---- field-population audit: nothing empty is read as zero -----------
    len_keys = ("len_ref_pos", "len_ref_vel", "len_ref_acc", "len_ref_eff",
                "len_fb_pos", "len_fb_vel", "len_fb_acc",
                "len_err_pos", "len_err_vel", "len_err_acc",
                "len_out_pos", "len_out_vel", "len_out_acc")
    field_lengths = {k: sorted({row[k] for row in cs["lengths"]}) for k in len_keys}
    always_empty = [k for k, v in field_lengths.items() if v == [0]]
    out["field_population"] = dict(
        observed_lengths=field_lengths,
        always_empty_fields=always_empty,
        reference_arrays_complete=(field_lengths["len_ref_pos"] == [N]
                                   and field_lengths["len_ref_vel"] == [N]
                                   and field_lengths["len_ref_acc"] == [N]),
        note="an empty array is treated as missing data, never as zero")

    # error.velocities is sized but, with a position-only command interface,
    # never written by this controller version. Assert that, then exclude it.
    ev_all = [v for row in cs["err_v"] for v in row if v is not None]
    out["error_velocities_identically_zero"] = bool(ev_all) and all(v == 0.0 for v in ev_all)
    out["error_velocities_excluded_as_non_measured"] = True

    # ---- sampling quality ------------------------------------------------
    def gaps(ts):
        return [ts[i] - ts[i - 1] for i in range(1, len(ts))]

    cs_gaps = gaps(cs["t"])
    js_gaps = gaps(js["t"])
    span = cs["t"][-1] - cs["t"][0]
    expected = span * C.CONTROLLER_UPDATE_RATE_HZ
    out["sampling"] = dict(
        controller_state=dict(
            samples=len(cs["t"]), sim_span_s=span,
            expected_samples=expected,
            coverage=len(cs["t"]) / expected if expected > 0 else float("nan"),
            mean_rate_hz=(len(cs["t"]) - 1) / span if span > 0 else float("nan"),
            max_gap_s=max(cs_gaps) if cs_gaps else float("nan"),
            gaps_over_threshold=sum(1 for g in cs_gaps if g > C.MAX_SIM_TIME_GAP_S),
            missing_samples_estimate=max(0, int(round(expected)) - len(cs["t"])),
            duplicate_or_zero_dt_samples=sum(1 for g in cs_gaps if g <= 0.0)),
        joint_states=dict(
            samples=len(js["t"]),
            sim_span_s=js["t"][-1] - js["t"][0],
            coverage=(len(js["t"]) / ((js["t"][-1] - js["t"][0]) * C.CONTROLLER_UPDATE_RATE_HZ)
                      if js["t"][-1] > js["t"][0] else float("nan")),
            max_gap_s=max(js_gaps) if js_gaps else float("nan"),
            gaps_over_threshold=sum(1 for g in js_gaps if g > C.MAX_SIM_TIME_GAP_S),
            missing_velocity_samples=sum(1 for row in js["vel"] if any(v is None for v in row))),
        wall_clock=dict(
            controller_state_wall_span_s=cs["wall"][-1] - cs["wall"][0],
            real_time_factor=span / max(cs["wall"][-1] - cs["wall"][0], 1e-9)))

    # ---- publication timing / jitter -------------------------------------
    sim_iv = [chunks[i]["publish_sim_s"] - chunks[i - 1]["publish_sim_s"]
              for i in range(1, len(chunks))]
    wall_iv = [chunks[i]["publish_wall_monotonic_s"] - chunks[i - 1]["publish_wall_monotonic_s"]
               for i in range(1, len(chunks))]
    arr = {m["n_points"]: m for m in loopback}
    latency = []
    for c, m in zip(chunks, loopback):
        latency.append(m["arrival_sim_s"] - c["publish_sim_s"])
    # Jitter must be measured against the clock the controller actually runs
    # on. The controller's time base is SIM time, so sim-time jitter against
    # the 1.0 s nominal is the quantity the contract gates. Wall intervals
    # additionally carry the sim/wall real-time factor (~0.98 here), so a wall
    # interval of 1.02 s is a faithful 1.0 s of sim time, not jitter;
    # dispersion about the mean wall interval is the RTF-free wall measure.
    # See CS03_EXPERIMENT_CONTRACT.md amendment A2.
    rtf = out["sampling"]["wall_clock"]["real_time_factor"]
    wall_nominal = C.CHUNK_PERIOD_S / rtf if rtf > 0 else float("nan")
    wall_mean = statistics.fmean(wall_iv) if wall_iv else float("nan")
    out["publication"] = dict(
        chunks_published=len(chunks), chunks_expected=record["chunks_expected"],
        chunks_on_wire=len(loopback),
        all_chunks_on_wire=(len(loopback) == len(chunks)),
        nominal_period_s=C.CHUNK_PERIOD_S,
        sim_intervals_s=sim_iv,
        actual_frequency_hz_sim=(1.0 / statistics.fmean(sim_iv)) if sim_iv else None,
        sim_jitter_max_abs_s=max((abs(iv - C.CHUNK_PERIOD_S) for iv in sim_iv), default=0.0),
        sim_jitter_stdev_s=(statistics.pstdev(sim_iv) if len(sim_iv) > 1 else 0.0),
        clock_resolution_floor_s=0.001,
        wall_intervals_s=wall_iv,
        actual_frequency_hz_wall=(1.0 / wall_mean) if wall_iv else None,
        measured_real_time_factor=rtf,
        wall_nominal_rtf_corrected_s=wall_nominal,
        wall_jitter_vs_rtf_corrected_nominal_max_abs_s=max(
            (abs(iv - wall_nominal) for iv in wall_iv), default=0.0),
        wall_jitter_dispersion_max_abs_s=max(
            (abs(iv - wall_mean) for iv in wall_iv), default=0.0),
        wall_jitter_stdev_s=(statistics.pstdev(wall_iv) if len(wall_iv) > 1 else 0.0),
        publish_to_wire_latency_s=latency,
        publish_to_wire_latency_max_s=max(latency, default=0.0),
        note=("sim-time jitter is quantised by /clock resolution (1 ms) and is "
              "what the contract gates, because the controller's time base is "
              "sim time; wall figures are reported RTF-corrected and as "
              "dispersion about the mean, never against a raw 1.0 s nominal"))

    # ---- reference metrics ------------------------------------------------
    seam_idx, away_idx = split_indices(cs["t"], seam_publish_times)
    per_joint = {}
    for i, joint in enumerate(C.ARM_JOINTS):
        ra = column(cs["ref_a"], i)
        rv = column(cs["ref_v"], i)
        if any(v is None for v in ra) or any(v is None for v in rv):
            per_joint[joint] = dict(unavailable="reference array had empty entries")
            continue
        # jerk is a RECONSTRUCTION; acc cross-check is a second reconstruction
        jerk = C.central_diff(cs["t"], ra)
        acc_check = C.central_diff(cs["t"], rv)
        d_acc = C.step_magnitudes(ra)
        resid_all = [abs(a - b) if (not C._isnan(a) and not C._isnan(b)) else float("nan")
                     for a, b in zip(ra, acc_check)]
        resid = [v for v in resid_all if not C._isnan(v)]
        per_joint[joint] = dict(
            ref_acc_peak=C.peak(ra), ref_acc_rms=C.rms(ra),
            ref_acc_peak_seam=C.peak(subset(ra, seam_idx)),
            ref_acc_rms_seam=C.rms(subset(ra, seam_idx)),
            ref_acc_peak_away=C.peak(subset(ra, away_idx)),
            ref_acc_rms_away=C.rms(subset(ra, away_idx)),
            ref_jerk_peak_reconstructed=C.peak(jerk), ref_jerk_rms_reconstructed=C.rms(jerk),
            ref_jerk_peak_seam=C.peak(subset(jerk, seam_idx)),
            ref_jerk_rms_seam=C.rms(subset(jerk, seam_idx)),
            ref_jerk_peak_away=C.peak(subset(jerk, away_idx)),
            ref_jerk_rms_away=C.rms(subset(jerk, away_idx)),
            ref_acc_step_max=C.peak(d_acc),
            ref_acc_step_max_seam=C.peak(subset(d_acc, seam_idx)),
            ref_acc_step_max_away=C.peak(subset(d_acc, away_idx)),
            ref_acc_numerical_crosscheck_max_abs_residual=max(resid) if resid else float("nan"),
            ref_acc_numerical_crosscheck_rms_residual=C.rms(resid),
            # A central difference of velocity cannot reproduce a step in
            # acceleration, so the residual is EXPECTED to concentrate at
            # seams. Away from seams it measures real agreement between the
            # controller's own analytic field and the numerical derivative.
            ref_acc_crosscheck_max_residual_seam=C.peak(subset(resid_all, seam_idx)),
            ref_acc_crosscheck_max_residual_away=C.peak(subset(resid_all, away_idx)),
            ref_acc_crosscheck_rms_residual_away=C.rms(subset(resid_all, away_idx)),
        )
    out["reference_per_joint"] = per_joint

    avail = [v for v in per_joint.values() if "unavailable" not in v]
    def agg(key, how=max):
        vals = [v[key] for v in avail if not C._isnan(v[key])]
        return how(vals) if vals else float("nan")
    out["reference_summary"] = dict(
        ref_acc_peak=agg("ref_acc_peak"), ref_acc_rms_max=agg("ref_acc_rms"),
        ref_acc_peak_seam=agg("ref_acc_peak_seam"),
        ref_acc_rms_seam_max=agg("ref_acc_rms_seam"),
        ref_acc_peak_away=agg("ref_acc_peak_away"),
        ref_acc_rms_away_max=agg("ref_acc_rms_away"),
        ref_jerk_peak_reconstructed=agg("ref_jerk_peak_reconstructed"),
        ref_jerk_rms_reconstructed_max=agg("ref_jerk_rms_reconstructed"),
        ref_jerk_peak_seam=agg("ref_jerk_peak_seam"),
        ref_jerk_peak_away=agg("ref_jerk_peak_away"),
        ref_acc_step_max=agg("ref_acc_step_max"),
        ref_acc_step_max_seam=agg("ref_acc_step_max_seam"),
        ref_acc_step_max_away=agg("ref_acc_step_max_away"),
        crosscheck_max_abs_residual=agg("ref_acc_numerical_crosscheck_max_abs_residual"),
        crosscheck_max_residual_seam=agg("ref_acc_crosscheck_max_residual_seam"),
        crosscheck_max_residual_away=agg("ref_acc_crosscheck_max_residual_away"),
        crosscheck_rms_residual_away=agg("ref_acc_crosscheck_rms_residual_away"))

    # ---- measured metrics -------------------------------------------------
    qv = []
    for i in range(N):
        qv += finite(column(q_js["vel"], i))
    noise_floor_vel = max((abs(v) for v in qv), default=float("nan"))
    q_acc_peak = float("nan")
    if len(q_js["t"]) > 4:
        peaks = []
        for i in range(N):
            vv = column(q_js["vel"], i)
            if any(v is None for v in vv):
                continue
            peaks.append(C.peak(C.central_diff(q_js["t"], vv)))
        q_acc_peak = max(peaks) if peaks else float("nan")

    meas = {}
    for i, joint in enumerate(C.ARM_JOINTS):
        mv = column(js["vel"], i)
        mp = column(js["pos"], i)
        if any(v is None for v in mv):
            meas[joint] = dict(unavailable="measured velocity had empty entries")
            continue
        macc = C.central_diff(js["t"], mv)
        mjerk = C.central_diff(js["t"], macc)
        # Second, independent reconstruction: differentiate measured POSITION
        # twice. Reported against the velocity-based one so the reader can see
        # which source carries more single-sample artefact, rather than being
        # asked to trust one. The gap between reported velocity and the
        # derivative of reported position measures that artefact directly.
        vel_from_pos = C.central_diff(js["t"], mp) if all(v is not None for v in mp) else []
        acc_from_pos = C.central_diff(js["t"], vel_from_pos) if vel_from_pos else []
        vel_disagreement = ([abs(a - b) for a, b in zip(mv, vel_from_pos)
                             if not C._isnan(b)] if vel_from_pos else [])
        s_idx, a_idx = split_indices(js["t"], seam_publish_times)
        meas[joint] = dict(
            meas_vel_peak=C.peak(mv),
            meas_acc_peak_reconstructed=C.peak(macc),
            meas_acc_rms_reconstructed=C.rms(macc),
            meas_acc_peak_seam=C.peak(subset(macc, s_idx)),
            meas_acc_peak_away=C.peak(subset(macc, a_idx)),
            meas_jerk_peak_reconstructed=C.peak(mjerk),
            meas_jerk_rms_reconstructed=C.rms(mjerk),
            meas_acc_peak_from_position=C.peak(acc_from_pos),
            meas_acc_rms_from_position=C.rms(acc_from_pos),
            reported_vel_vs_derivative_of_pos_max_abs=C.peak(vel_disagreement),
            reported_vel_vs_derivative_of_pos_rms=C.rms(vel_disagreement))
    out["measured_per_joint"] = meas
    mavail = [v for v in meas.values() if "unavailable" not in v]
    out["measured_summary"] = dict(
        quiescent_velocity_noise_floor_rad_s=noise_floor_vel,
        quiescent_reconstructed_acc_noise_floor_rad_s2=q_acc_peak,
        meas_vel_peak=max((v["meas_vel_peak"] for v in mavail), default=float("nan")),
        meas_acc_peak_reconstructed=max((v["meas_acc_peak_reconstructed"] for v in mavail),
                                        default=float("nan")),
        meas_acc_rms_reconstructed_max=max((v["meas_acc_rms_reconstructed"] for v in mavail),
                                           default=float("nan")),
        meas_acc_peak_seam=max((v["meas_acc_peak_seam"] for v in mavail), default=float("nan")),
        meas_acc_peak_away=max((v["meas_acc_peak_away"] for v in mavail), default=float("nan")),
        meas_jerk_peak_reconstructed=max((v["meas_jerk_peak_reconstructed"] for v in mavail),
                                         default=float("nan")),
        meas_acc_peak_from_position=max((v.get("meas_acc_peak_from_position", float("nan"))
                                         for v in mavail), default=float("nan")),
        reported_vel_vs_derivative_of_pos_max_abs=max(
            (v.get("reported_vel_vs_derivative_of_pos_max_abs", float("nan"))
             for v in mavail), default=float("nan")),
        note=("measured acceleration and jerk are RECONSTRUCTIONS. /joint_states "
              "carries no acceleration field. Both reconstructions are reported; "
              "the at-rest quiescent floor is ~1e-13 rad/s and is NOT the "
              "relevant floor for a moving joint -- condition A0, the "
              "uninterrupted reference, is the empirical artefact floor for a "
              "moving joint and is reported as such"))
    msum = out["measured_summary"]
    msum["measured_acc_above_noise_floor"] = (
        msum["meas_acc_peak_reconstructed"] > msum["quiescent_reconstructed_acc_noise_floor_rad_s2"]
        if not C._isnan(msum["quiescent_reconstructed_acc_noise_floor_rad_s2"]) else None)

    # ---- tracking error --------------------------------------------------
    track = []
    for row_ref, row_fb in zip(cs["ref_p"], cs["fb_p"]):
        if any(v is None for v in row_ref) or any(v is None for v in row_fb):
            continue
        track.append(max(abs(row_ref[i] - row_fb[i]) for i in range(N)))
    out["tracking"] = dict(
        max_abs_tracking_error_rad=max(track) if track else float("nan"),
        rms_tracking_error_rad=C.rms(track),
        live_guard_max_abs_rad=record.get("max_abs_tracking_error_rad"),
        live_guard_joint=record.get("max_abs_tracking_error_joint"),
        abort_threshold_rad=C.ABORT_TRACKING_ERR_RAD,
        controller_trajectory_constraint_rad=C.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD,
        within_abort_threshold=(max(track) <= C.ABORT_TRACKING_ERR_RAD) if track else None)

    # ---- per-seam detail, replacement marker, alignment verification -----
    #
    # PRIMARY seam marker: reference.time_from_start. It is the sampled
    # trajectory point's own time inside whatever trajectory the controller is
    # currently executing, so it RESETS when a trajectory is replaced. That
    # reset is present at every replacement whether or not the replacement
    # produces a discontinuity, which the max-|delta a| detector is not: a
    # seam with no discontinuity has no extremum to find. See
    # CS03_EXPERIMENT_CONTRACT.md amendment A1.
    #
    # SECONDARY marker: the largest consecutive-sample reference acceleration
    # step in the window. A seam counts as DISCONTINUITY-DETECTABLE only when
    # that step exceeds DETECTABLE_STEP_FACTOR x the run's own away-from-seam
    # step baseline; otherwise it is recorded as having no detectable step,
    # which is a result, not a validity failure.
    away_step_baseline = out["reference_summary"]["ref_acc_step_max_away"]
    ref_tfs = cs["ref_tfs"]
    have_tfs = all(v is not None for v in ref_tfs)
    seams = []
    for k, S in enumerate(seam_publish_times, start=1):
        lo, hi = S - C.SEAM_WINDOW_PRE_S, S + C.SEAM_WINDOW_POST_S
        idx = [i for i, ti in enumerate(cs["t"]) if lo <= ti <= hi]
        if len(idx) < 5:
            seams.append(dict(seam=k, publish_sim_s=S, usable=False,
                              reason="fewer than 5 samples in window"))
            continue
        # primary: first time_from_start reset inside the window
        reset_t, reset_from, reset_to = float("nan"), None, None
        if have_tfs:
            for j in idx:
                if j == 0:
                    continue
                if ref_tfs[j] < ref_tfs[j - 1] - 1e-9:
                    reset_t, reset_from, reset_to = cs["t"][j], ref_tfs[j - 1], ref_tfs[j]
                    break
        # secondary: acceleration steps. A seam has TWO of them -- one where
        # the controller enters the blend (at the measured adoption instant)
        # and one where it leaves it, one blend window later. Which is larger
        # varies, so they are measured SEPARATELY, each anchored on the
        # measured adoption instant rather than on the publish stamp. See
        # CS03_EXPERIMENT_CONTRACT.md amendment A6.
        def max_step(lo_t, hi_t):
            best_local = None
            for i, joint in enumerate(C.ARM_JOINTS):
                ra = column(cs["ref_a"], i)
                for j in range(1, len(cs["t"])):
                    if not (lo_t <= cs["t"][j] <= hi_t):
                        continue
                    if ra[j] is None or ra[j - 1] is None:
                        continue
                    step = abs(ra[j] - ra[j - 1])
                    if best_local is None or step > best_local[0]:
                        best_local = (step, cs["t"][j], joint)
            return best_local

        best = max_step(lo, hi)
        step_mag = best[0] if best else float("nan")
        step_t = best[1] if best else float("nan")
        detectable = (not C._isnan(step_mag) and not C._isnan(away_step_baseline)
                      and step_mag > DETECTABLE_STEP_FACTOR * away_step_baseline)
        marker_t = reset_t if not C._isnan(reset_t) else step_t
        marker_src = ("reference.time_from_start reset" if not C._isnan(reset_t)
                      else "max |delta a_ref| in window")
        T = C.CONTROL_PERIOD_S
        B = C.BLEND_WINDOW_S
        entry = exit_ = None
        blend_peak = float("nan")
        if not C._isnan(marker_t):
            entry = max_step(marker_t - T, marker_t + 2 * T)
            exit_ = max_step(marker_t + B - 2 * T, marker_t + B + 3 * T)
            bidx = [i for i, ti in enumerate(cs["t"]) if marker_t <= ti <= marker_t + B]
            if bidx:
                blend_peak = max(
                    (C.peak([column(cs["ref_a"], i)[j] for j in bidx]) for i in range(N)))
        def det(x):
            return (x is not None and not C._isnan(away_step_baseline)
                    and x[0] > DETECTABLE_STEP_FACTOR * away_step_baseline)
        seams.append(dict(
            seam=k, publish_sim_s=S, usable=True,
            samples_in_window=len(idx),
            replacement_marker_source=marker_src,
            replacement_marker_sim_s=marker_t,
            replacement_observed=(not C._isnan(marker_t)),
            time_from_start_reset_sim_s=reset_t,
            time_from_start_before_reset_s=reset_from,
            time_from_start_after_reset_s=reset_to,
            marker_minus_publish_s=marker_t - S if not C._isnan(marker_t) else float("nan"),
            aligned_within_2_control_periods=(
                abs(marker_t - S) <= 2 * C.CONTROL_PERIOD_S
                if not C._isnan(marker_t) else False),
            adoption_latency_s=marker_t - S if not C._isnan(marker_t) else float("nan"),
            adoption_within_expected_2_control_periods=(
                0.0 <= (marker_t - S) <= 2 * C.CONTROL_PERIOD_S
                if not C._isnan(marker_t) else False),
            attributable_to_this_publication=(
                0.0 <= (marker_t - S) <= 0.5 * C.CHUNK_PERIOD_S
                if not C._isnan(marker_t) else False),
            max_ref_acc_step=step_mag,
            max_ref_acc_step_joint=best[2] if best else None,
            max_ref_acc_step_sim_s=step_t,
            step_minus_publish_s=step_t - S if not C._isnan(step_t) else float("nan"),
            step_minus_marker_s=(step_t - marker_t
                                 if not C._isnan(step_t) and not C._isnan(marker_t)
                                 else float("nan")),
            blend_entry_step=entry[0] if entry else float("nan"),
            blend_entry_step_joint=entry[2] if entry else None,
            blend_entry_step_detectable=det(entry),
            blend_exit_step=exit_[0] if exit_ else float("nan"),
            blend_exit_step_joint=exit_[2] if exit_ else None,
            blend_exit_step_detectable=det(exit_),
            larger_step_at=("entry" if entry and exit_ and entry[0] >= exit_[0]
                            else ("exit" if entry and exit_ else None)),
            ref_acc_peak_in_blend_window=blend_peak,
            discontinuity_detectable=detectable,
            away_from_seam_step_baseline=away_step_baseline,
            step_over_baseline_ratio=(step_mag / away_step_baseline
                                      if away_step_baseline and away_step_baseline > 0
                                      else float("nan")),
            ref_acc_peak_in_window=max(
                (C.peak([column(cs["ref_a"], i)[j] for j in idx]) for i in range(N))),
        ))
    out["seams"] = seams
    usable = [s for s in seams if s.get("usable")]
    detectable_seams = [s for s in usable if s["discontinuity_detectable"]]
    out["seam_summary"] = dict(
        seams_expected=C.SEAM_COUNT if cond != "A0" else 0,
        seams_found=len(usable),
        replacements_observed=sum(1 for s in usable if s["replacement_observed"]),
        all_replacements_observed=(all(s["replacement_observed"] for s in usable)
                                   if usable else None),
        all_attributable=(all(s["attributable_to_this_publication"] for s in usable)
                          if usable else None),
        all_aligned=all(s["aligned_within_2_control_periods"] for s in usable) if usable else None,
        adoption_latency_s=[s["adoption_latency_s"] for s in usable],
        adoption_latency_max_s=max((s["adoption_latency_s"] for s in usable
                                    if not C._isnan(s["adoption_latency_s"])),
                                   default=float("nan")),
        adoption_latency_median_s=(statistics.median(
            [s["adoption_latency_s"] for s in usable
             if not C._isnan(s["adoption_latency_s"])]) if usable else float("nan")),
        seams_adopted_within_2_control_periods=sum(
            1 for s in usable if s["adoption_within_expected_2_control_periods"]),
        marker_offset_max_abs_s=max((abs(s["marker_minus_publish_s"]) for s in usable
                                     if not C._isnan(s["marker_minus_publish_s"])),
                                    default=float("nan")),
        blend_entry_step_max=max((s["blend_entry_step"] for s in usable
                                  if not C._isnan(s["blend_entry_step"])),
                                 default=float("nan")),
        blend_entry_step_mean=(statistics.fmean(
            [s["blend_entry_step"] for s in usable
             if not C._isnan(s["blend_entry_step"])]) if usable else float("nan")),
        blend_exit_step_max=max((s["blend_exit_step"] for s in usable
                                 if not C._isnan(s["blend_exit_step"])),
                                default=float("nan")),
        blend_exit_step_mean=(statistics.fmean(
            [s["blend_exit_step"] for s in usable
             if not C._isnan(s["blend_exit_step"])]) if usable else float("nan")),
        seams_with_detectable_entry_step=sum(
            1 for s in usable if s["blend_entry_step_detectable"]),
        seams_with_detectable_exit_step=sum(
            1 for s in usable if s["blend_exit_step_detectable"]),
        ref_acc_peak_in_blend_window_max=max(
            (s["ref_acc_peak_in_blend_window"] for s in usable
             if not C._isnan(s["ref_acc_peak_in_blend_window"])), default=float("nan")),
        seams_with_detectable_discontinuity=len(detectable_seams),
        detectable_seams_larger_step_at_entry=sum(
            1 for s in detectable_seams if s["larger_step_at"] == "entry"),
        detectable_seams_larger_step_at_exit=sum(
            1 for s in detectable_seams if s["larger_step_at"] == "exit"),
        detectable_step_factor=DETECTABLE_STEP_FACTOR,
        max_ref_acc_step_over_seams=max((s["max_ref_acc_step"] for s in usable),
                                        default=float("nan")),
        mean_ref_acc_step_over_seams=(statistics.fmean([s["max_ref_acc_step"] for s in usable])
                                      if usable else float("nan")),
        min_ref_acc_step_over_seams=min((s["max_ref_acc_step"] for s in usable),
                                        default=float("nan")),
        max_ref_acc_step_over_detectable_seams=max(
            (s["max_ref_acc_step"] for s in detectable_seams), default=float("nan")),
        mean_ref_acc_step_over_detectable_seams=(
            statistics.fmean([s["max_ref_acc_step"] for s in detectable_seams])
            if detectable_seams else float("nan")))

    # ---- replacement verification ----------------------------------------
    # A single chunk reaches only motion time CHUNK_HORIZON_S and stops there
    # with zero velocity, so arriving at P0+DELTA proves the later chunks were
    # consumed. For A1 the chunk CONTENTS are identical by construction, so
    # content-based discrimination is impossible and is reported as such.
    p0 = record["p0"]
    stop_if_only_first_chunk, _, _ = C.reference_state(C.CHUNK_HORIZON_S, p0)
    final = record.get("final_posture")
    # Completion is judged against the posture that was actually COMMANDED --
    # the last point of the last published chunk. In A2 and A4 the last chunk
    # is an odd one and carries the frozen position perturbation, so the
    # commanded endpoint is deliberately P0+DELTA+eps_p and comparing against
    # the unperturbed P0+DELTA would fail a run for obeying the contract.
    # See CS03_EXPERIMENT_CONTRACT.md amendment A5.
    commanded_final = list(chunks[-1]["points"][-1]["positions"]) if chunks else None
    nominal_target = record["target_final"]
    err_vs_commanded = (max(abs(final[i] - commanded_final[i]) for i in range(N))
                        if final and commanded_final else None)
    out["replacement_verification"] = dict(
        final_posture=final,
        commanded_final_posture=commanded_final,
        nominal_reference_endpoint=nominal_target,
        final_max_err_vs_commanded_rad=err_vs_commanded,
        final_within_goal_tolerance=(
            err_vs_commanded is not None
            and err_vs_commanded <= C.CONTROLLER_GOAL_CONSTRAINT_RAD),
        final_max_err_vs_nominal_reference_rad=record.get("final_posture_max_err_rad"),
        posture_if_only_first_chunk_executed=stop_if_only_first_chunk,
        final_distinguishable_from_first_chunk_only=(
            max(abs(final[i] - stop_if_only_first_chunk[i]) for i in range(N)) > 0.05
            if final else None),
        all_chunks_observed_on_wire=out["publication"]["all_chunks_on_wire"],
        seam_signature_present=(out["seam_summary"]["max_ref_acc_step_over_seams"]
                                > out["reference_summary"]["ref_acc_step_max_away"] * 5
                                if usable else None),
        content_discrimination_possible=(cond in ("A2", "A4")),
        note=("A1 and A3 chunk positions are identical to the reference by "
              "construction, so replacement is verified by wire observation, "
              "by the seam acceleration signature, and by the final posture "
              "being unreachable from the first chunk alone"))

    # ---- validity --------------------------------------------------------
    s = out["sampling"]
    reasons = list(out["invalid_reasons"])
    if s["controller_state"]["coverage"] < C.MIN_SAMPLE_COVERAGE:
        reasons.append(f"controller_state coverage {s['controller_state']['coverage']:.4f} "
                       f"< {C.MIN_SAMPLE_COVERAGE}")
    if s["joint_states"]["coverage"] < C.MIN_SAMPLE_COVERAGE:
        reasons.append(f"joint_states coverage {s['joint_states']['coverage']:.4f} "
                       f"< {C.MIN_SAMPLE_COVERAGE}")
    if s["controller_state"]["max_gap_s"] > C.MAX_SIM_TIME_GAP_S:
        reasons.append(f"controller_state max sim gap {s['controller_state']['max_gap_s']:.4f} s "
                       f"> {C.MAX_SIM_TIME_GAP_S} s")
    if out["publication"]["chunks_published"] != record["chunks_expected"]:
        reasons.append("not every chunk was published")
    if not out["publication"]["all_chunks_on_wire"]:
        reasons.append("not every chunk was observed on the wire")
    expected_seams = C.SEAM_COUNT if cond != "A0" else 0
    if len(usable) != expected_seams:
        reasons.append(f"{len(usable)} usable seams, expected {expected_seams}")
    if usable and not out["seam_summary"]["all_replacements_observed"]:
        reasons.append("a chunk replacement was not observed in its seam window")
    if usable and not out["seam_summary"]["all_attributable"]:
        reasons.append("a replacement marker could not be attributed to its "
                       "publication (outside [0, half a chunk period])")
    if out["publication"]["sim_jitter_max_abs_s"] > C.MAX_PUBLISH_JITTER_S:
        reasons.append(f"sim publication jitter "
                       f"{out['publication']['sim_jitter_max_abs_s']:.4f} s "
                       f"> {C.MAX_PUBLISH_JITTER_S} s")
    if out["publication"]["wall_jitter_dispersion_max_abs_s"] > C.MAX_PUBLISH_JITTER_S:
        reasons.append(f"wall publication interval dispersion "
                       f"{out['publication']['wall_jitter_dispersion_max_abs_s']:.4f} s "
                       f"> {C.MAX_PUBLISH_JITTER_S} s")
    if not out["field_population"]["reference_arrays_complete"]:
        reasons.append("a reference array was not length 6 on every sample")
    if not out["error_velocities_identically_zero"]:
        reasons.append("error.velocities was NOT identically zero -- the "
                       "non-measured-field assumption needs re-deriving")
    if not out["replacement_verification"]["final_within_goal_tolerance"]:
        reasons.append(
            f"final posture {out['replacement_verification']['final_max_err_vs_commanded_rad']} "
            f"rad from the COMMANDED endpoint, outside the "
            f"{C.CONTROLLER_GOAL_CONSTRAINT_RAD} rad goal tolerance")
    if out["aborted"]:
        reasons.append("run aborted")
    out["invalid_reasons"] = reasons
    out["valid"] = not reasons
    return out


# --------------------------------------------------------------------------
# Aggregation
# --------------------------------------------------------------------------

AGG_KEYS = [
    ("ref_acc_peak", "reference_summary", "ref_acc_peak"),
    ("ref_acc_rms_max", "reference_summary", "ref_acc_rms_max"),
    ("ref_acc_peak_seam", "reference_summary", "ref_acc_peak_seam"),
    ("ref_acc_peak_away", "reference_summary", "ref_acc_peak_away"),
    ("ref_acc_step_max", "reference_summary", "ref_acc_step_max"),
    ("ref_acc_step_max_seam", "reference_summary", "ref_acc_step_max_seam"),
    ("ref_acc_step_max_away", "reference_summary", "ref_acc_step_max_away"),
    ("ref_jerk_peak_reconstructed", "reference_summary", "ref_jerk_peak_reconstructed"),
    ("ref_jerk_rms_reconstructed_max", "reference_summary", "ref_jerk_rms_reconstructed_max"),
    ("ref_jerk_peak_seam", "reference_summary", "ref_jerk_peak_seam"),
    ("ref_jerk_peak_away", "reference_summary", "ref_jerk_peak_away"),
    ("meas_acc_peak_reconstructed", "measured_summary", "meas_acc_peak_reconstructed"),
    ("meas_acc_rms_reconstructed_max", "measured_summary", "meas_acc_rms_reconstructed_max"),
    ("meas_acc_peak_seam", "measured_summary", "meas_acc_peak_seam"),
    ("meas_acc_peak_away", "measured_summary", "meas_acc_peak_away"),
    ("meas_jerk_peak_reconstructed", "measured_summary", "meas_jerk_peak_reconstructed"),
    ("meas_acc_peak_from_position", "measured_summary", "meas_acc_peak_from_position"),
    ("reported_vel_vs_derivative_of_pos_max_abs", "measured_summary",
     "reported_vel_vs_derivative_of_pos_max_abs"),
    ("quiescent_velocity_noise_floor_rad_s", "measured_summary",
     "quiescent_velocity_noise_floor_rad_s"),
    ("quiescent_reconstructed_acc_noise_floor_rad_s2", "measured_summary",
     "quiescent_reconstructed_acc_noise_floor_rad_s2"),
    ("max_abs_tracking_error_rad", "tracking", "max_abs_tracking_error_rad"),
    ("actual_frequency_hz_wall", "publication", "actual_frequency_hz_wall"),
    ("wall_jitter_max_abs_s", "publication", "wall_jitter_max_abs_s"),
    ("wall_jitter_stdev_s", "publication", "wall_jitter_stdev_s"),
    ("publish_to_wire_latency_max_s", "publication", "publish_to_wire_latency_max_s"),
    ("max_ref_acc_step_over_seams", "seam_summary", "max_ref_acc_step_over_seams"),
    ("mean_ref_acc_step_over_seams", "seam_summary", "mean_ref_acc_step_over_seams"),
    ("min_ref_acc_step_over_seams", "seam_summary", "min_ref_acc_step_over_seams"),
    ("max_ref_acc_step_over_detectable_seams", "seam_summary",
     "max_ref_acc_step_over_detectable_seams"),
    ("marker_offset_max_abs_s", "seam_summary", "marker_offset_max_abs_s"),
    ("adoption_latency_max_s", "seam_summary", "adoption_latency_max_s"),
    ("adoption_latency_median_s", "seam_summary", "adoption_latency_median_s"),
    ("blend_entry_step_max", "seam_summary", "blend_entry_step_max"),
    ("blend_entry_step_mean", "seam_summary", "blend_entry_step_mean"),
    ("blend_exit_step_max", "seam_summary", "blend_exit_step_max"),
    ("blend_exit_step_mean", "seam_summary", "blend_exit_step_mean"),
    ("ref_acc_peak_in_blend_window_max", "seam_summary", "ref_acc_peak_in_blend_window_max"),
    ("crosscheck_max_residual_away", "reference_summary", "crosscheck_max_residual_away"),
    ("crosscheck_max_residual_seam", "reference_summary", "crosscheck_max_residual_seam"),
    ("sim_jitter_max_abs_s", "publication", "sim_jitter_max_abs_s"),
    ("wall_jitter_dispersion_max_abs_s", "publication", "wall_jitter_dispersion_max_abs_s"),
    ("measured_real_time_factor", "publication", "measured_real_time_factor"),
]


def aggregate(runs: list[dict]) -> dict:
    by_cond: dict[str, dict] = {}
    for cond in C.CONDITIONS:
        cruns = [r for r in runs if r["condition"] == cond]
        valid = [r for r in cruns if r.get("valid")]
        entry: dict = dict(
            condition=cond, description=C.CONDITION_DESC[cond],
            attempts=len(cruns), valid_reps=len(valid),
            aborted_runs=sum(1 for r in cruns if r.get("aborted")),
            invalid_runs=[dict(repetition=r["repetition"], reasons=r["invalid_reasons"])
                          for r in cruns if not r.get("valid")],
            meets_three_valid_reps=(len(valid) >= C.VALID_REPS_REQUIRED),
            missing_samples_total=sum(
                r["sampling"]["controller_state"]["missing_samples_estimate"]
                for r in valid if "sampling" in r),
            seams_found_total=sum(r["seam_summary"]["seams_found"] for r in valid
                                  if "seam_summary" in r),
        )
        metrics: dict = {}
        for name, group, key in AGG_KEYS:
            vals = [r[group][key] for r in valid
                    if group in r and not C._isnan(r[group].get(key, float("nan")))]
            if vals:
                metrics[name] = dict(
                    mean=statistics.fmean(vals), min=min(vals), max=max(vals),
                    stdev=(statistics.pstdev(vals) if len(vals) > 1 else 0.0), n=len(vals))
        entry["metrics"] = metrics
        step = metrics.get("max_ref_acc_step_over_seams")
        if step and step["mean"] > 0:
            spread = (step["max"] - step["min"]) / step["mean"]
            entry["repeatability_seam_step_spread_fraction"] = spread
            entry["repeatability_within_25_percent"] = spread <= 0.25
        by_cond[cond] = entry
    return by_cond


# --------------------------------------------------------------------------
# Plots
# --------------------------------------------------------------------------

def make_plots(campaign: Path, runs: list[dict], out_dir: Path) -> list[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir.mkdir(parents=True, exist_ok=True)
    made: list[str] = []
    joint = "wrist_3_joint"
    ji = C.ARM_JOINTS.index(joint)

    # ---- one detail figure per condition (first valid rep) ---------------
    for cond in C.CONDITIONS:
        pick = next((r for r in runs if r["condition"] == cond and r.get("valid")), None)
        if pick is None:
            pick = next((r for r in runs if r["condition"] == cond), None)
        if pick is None or "sampling" not in pick:
            continue
        run_dir = Path(pick["run_dir"])
        rec = json.loads((run_dir / "run_record.json").read_text())
        cs = load_cs(run_dir / rec["evidence_files"]["controller_state"])
        js = load_js(run_dir / rec["evidence_files"]["joint_states"])
        pub = json.loads((run_dir / rec["evidence_files"]["published_commands"]).read_text())
        t0 = pub["t0_sim_s"]
        seam_t = [c["publish_sim_s"] for c in pub["chunks"] if c["chunk_index"] >= 1]

        t = [v - t0 for v in cs["t"]]
        ra = column(cs["ref_a"], ji)
        rv = column(cs["ref_v"], ji)
        jerk = C.central_diff(cs["t"], ra) if all(v is not None for v in ra) else []
        mt = [v - t0 for v in js["t"]]
        mv = column(js["vel"], ji)
        macc = C.central_diff(js["t"], mv) if all(v is not None for v in mv) else []

        fig, axes = plt.subplots(4, 1, figsize=(11, 11), sharex=True)
        fig.suptitle(f"CS0.3 {cond} — {C.CONDITION_DESC[cond]}\n"
                     f"{joint}, rep {pick['repetition']}, 500 Hz controller_state"
                     + ("" if pick.get("valid") else "   [RUN NOT VALID]"))
        axes[0].plot(t, rv, lw=0.9, color="tab:blue", label="reference velocity")
        axes[0].plot(mt, mv, lw=0.6, color="tab:orange", alpha=0.8,
                     label="measured velocity")
        axes[0].set_ylabel("rad/s")
        axes[1].plot(t, ra, lw=0.9, color="tab:blue",
                     label="reference acceleration (controller field)")
        axes[1].set_ylabel("rad/s²")
        if jerk:
            axes[2].plot(t, jerk, lw=0.7, color="tab:red",
                         label="reference jerk (central difference, Δt≈2 ms)")
        axes[2].set_ylabel("rad/s³")
        if macc:
            axes[3].plot(mt, macc, lw=0.6, color="tab:orange",
                         label="measured acceleration (central difference)")
        axes[3].set_ylabel("rad/s²")
        axes[3].set_xlabel("time since first chunk publication (s)")
        for ax in axes:
            for s in seam_t:
                ax.axvline(s - t0, color="k", ls="--", lw=0.8, alpha=0.55)
            ax.grid(alpha=0.25)
            ax.legend(loc="upper right", fontsize=8)
        if seam_t:
            axes[0].text(seam_t[0] - t0, axes[0].get_ylim()[1],
                         " chunk boundaries", fontsize=8, va="top")
        path = out_dir / f"cs03_{cond}_detail.png"
        fig.tight_layout()
        fig.savefig(path, dpi=130)
        plt.close(fig)
        made.append(str(path))

        # ---- seam zoom -------------------------------------------------
        if seam_t:
            fig, axes = plt.subplots(1, len(seam_t), figsize=(3.1 * len(seam_t), 3.6),
                                     sharey=True)
            if len(seam_t) == 1:
                axes = [axes]
            for ax, (k, S) in zip(axes, enumerate(seam_t, start=1)):
                idx = [i for i, ti in enumerate(cs["t"])
                       if S - 0.02 <= ti <= S + C.SEAM_WINDOW_POST_S]
                ax.plot([(cs["t"][i] - S) * 1e3 for i in idx], [ra[i] for i in idx],
                        lw=1.1, color="tab:blue")
                ax.axvline(0.0, color="k", ls="--", lw=0.9)
                ax.axvspan(0.0, C.BLEND_WINDOW_S * 1e3, color="tab:green", alpha=0.12)
                ax.set_title(f"seam {k}", fontsize=9)
                ax.set_xlabel("ms from publication")
                ax.grid(alpha=0.25)
            axes[0].set_ylabel("reference acceleration (rad/s²)")
            fig.suptitle(f"CS0.3 {cond}: reference acceleration at each chunk boundary "
                         f"({joint}); shaded = 50 ms blend window")
            path = out_dir / f"cs03_{cond}_seam_zoom.png"
            fig.tight_layout()
            fig.savefig(path, dpi=130)
            plt.close(fig)
            made.append(str(path))

    # ---- cross-condition comparison -------------------------------------
    agg = aggregate(runs)
    conds = [c for c in C.CONDITIONS if agg[c]["metrics"]]
    if conds:
        fig, axes = plt.subplots(1, 3, figsize=(14, 4.4))
        def bars(ax, key, title, ylabel, logy=True):
            means = [agg[c]["metrics"].get(key, {}).get("mean", float("nan")) for c in conds]
            lo = [agg[c]["metrics"].get(key, {}).get("min", float("nan")) for c in conds]
            hi = [agg[c]["metrics"].get(key, {}).get("max", float("nan")) for c in conds]
            err = [[max(m - l, 0) for m, l in zip(means, lo)],
                   [max(h - m, 0) for m, h in zip(means, hi)]]
            ax.bar(conds, means, yerr=err, capsize=4, color="tab:blue", alpha=0.85)
            ax.set_title(title, fontsize=10)
            ax.set_ylabel(ylabel)
            if logy:
                ax.set_yscale("log")
            ax.grid(alpha=0.25, axis="y")
        bars(axes[0], "ref_acc_step_max_seam",
             "max |Δa_ref| per 2 ms sample,\nseam-local", "rad/s²")
        bars(axes[1], "ref_acc_peak_seam", "peak |a_ref|, seam-local", "rad/s²")
        bars(axes[2], "meas_acc_peak_reconstructed",
             "peak reconstructed measured |a|", "rad/s²")
        fig.suptitle("CS0.3 condition comparison (mean over valid repetitions, "
                     "bars span min..max)")
        path = out_dir / "cs03_condition_comparison.png"
        fig.tight_layout()
        fig.savefig(path, dpi=130)
        plt.close(fig)
        made.append(str(path))
    return made


# --------------------------------------------------------------------------

def write_tables(out_dir: Path, runs: list[dict], agg: dict) -> list[str]:
    paths = []
    per_run = out_dir / "cs03_per_run_results.csv"
    cols = ["condition", "repetition", "valid", "aborted",
            "cs_samples", "cs_coverage", "cs_max_gap_s", "missing_samples",
            "js_samples", "js_coverage",
            "chunks_published", "chunks_on_wire", "seams_found",
            "replacements_observed", "all_attributable",
            "seams_adopted_within_2_ctrl_periods", "adoption_latency_max_s",
            "blend_entry_step_max", "blend_exit_step_max",
            "seams_with_detectable_discontinuity",
            "pub_freq_hz_sim", "sim_jitter_max_s", "wall_jitter_dispersion_max_s",
            "measured_rtf", "publish_to_wire_max_s",
            "ref_acc_peak", "ref_acc_rms_max", "ref_acc_peak_seam", "ref_acc_peak_away",
            "ref_acc_step_max_seam", "ref_acc_step_max_away",
            "ref_jerk_peak", "ref_jerk_rms_max", "ref_jerk_peak_seam", "ref_jerk_peak_away",
            "crosscheck_resid_away", "crosscheck_resid_seam",
            "meas_acc_peak", "meas_acc_peak_from_position", "meas_jerk_peak",
            "meas_vel_rest_noise_floor", "meas_acc_rest_noise_floor",
            "reported_vel_vs_dpos_max",
            "max_tracking_err_rad", "final_err_vs_commanded_rad", "invalid_reasons"]
    with per_run.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in runs:
            if "sampling" not in r:
                w.writerow([r["condition"], r["repetition"], r.get("valid"), r.get("aborted")]
                           + [""] * (len(cols) - 5) + ["; ".join(r["invalid_reasons"])])
                continue
            s, rs, ms, tr, pb, ss = (r["sampling"], r["reference_summary"],
                                     r["measured_summary"], r["tracking"],
                                     r["publication"], r["seam_summary"])
            rv = r["replacement_verification"]
            w.writerow([
                r["condition"], r["repetition"], r.get("valid"), r.get("aborted"),
                s["controller_state"]["samples"], f"{s['controller_state']['coverage']:.5f}",
                f"{s['controller_state']['max_gap_s']:.6f}",
                s["controller_state"]["missing_samples_estimate"],
                s["joint_states"]["samples"], f"{s['joint_states']['coverage']:.5f}",
                pb["chunks_published"], pb["chunks_on_wire"],
                ss["seams_found"], ss["replacements_observed"], ss["all_attributable"],
                ss["seams_adopted_within_2_control_periods"],
                f"{ss['adoption_latency_max_s']:.6f}"
                if not C._isnan(ss["adoption_latency_max_s"]) else "",
                f"{ss['blend_entry_step_max']:.6f}"
                if not C._isnan(ss["blend_entry_step_max"]) else "",
                f"{ss['blend_exit_step_max']:.6f}"
                if not C._isnan(ss["blend_exit_step_max"]) else "",
                ss["seams_with_detectable_discontinuity"],
                f"{pb['actual_frequency_hz_sim']:.5f}" if pb["actual_frequency_hz_sim"] else "",
                f"{pb['sim_jitter_max_abs_s']:.6f}",
                f"{pb['wall_jitter_dispersion_max_abs_s']:.6f}",
                f"{pb['measured_real_time_factor']:.5f}",
                f"{pb['publish_to_wire_latency_max_s']:.6f}",
                f"{rs['ref_acc_peak']:.6f}", f"{rs['ref_acc_rms_max']:.6f}",
                f"{rs['ref_acc_peak_seam']:.6f}", f"{rs['ref_acc_peak_away']:.6f}",
                f"{rs['ref_acc_step_max_seam']:.6f}", f"{rs['ref_acc_step_max_away']:.6f}",
                f"{rs['ref_jerk_peak_reconstructed']:.4f}",
                f"{rs['ref_jerk_rms_reconstructed_max']:.4f}",
                f"{rs['ref_jerk_peak_seam']:.4f}", f"{rs['ref_jerk_peak_away']:.4f}",
                f"{rs['crosscheck_max_residual_away']:.3e}",
                f"{rs['crosscheck_max_residual_seam']:.3e}",
                f"{ms['meas_acc_peak_reconstructed']:.6f}",
                f"{ms['meas_acc_peak_from_position']:.6f}",
                f"{ms['meas_jerk_peak_reconstructed']:.4f}",
                f"{ms['quiescent_velocity_noise_floor_rad_s']:.3e}",
                f"{ms['quiescent_reconstructed_acc_noise_floor_rad_s2']:.3e}",
                f"{ms['reported_vel_vs_derivative_of_pos_max_abs']:.4e}",
                f"{tr['max_abs_tracking_error_rad']:.6f}",
                f"{rv['final_max_err_vs_commanded_rad']:.6f}"
                if rv["final_max_err_vs_commanded_rad"] is not None else "",
                "; ".join(r["invalid_reasons"])])
    paths.append(str(per_run))

    per_cond = out_dir / "cs03_per_condition_results.csv"
    keys = [k for k, _, _ in AGG_KEYS]
    with per_cond.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["condition", "attempts", "valid_reps", "aborted_runs",
                    "missing_samples_total", "seams_found_total"]
                   + [f"{k}_{stat}" for k in keys for stat in ("mean", "min", "max")])
        for cond in C.CONDITIONS:
            e = agg[cond]
            row = [cond, e["attempts"], e["valid_reps"], e["aborted_runs"],
                   e["missing_samples_total"], e["seams_found_total"]]
            for k in keys:
                m = e["metrics"].get(k)
                row += ([f"{m['mean']:.6g}", f"{m['min']:.6g}", f"{m['max']:.6g}"]
                        if m else ["", "", ""])
            w.writerow(row)
    paths.append(str(per_cond))
    return paths


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args()
    campaign = Path(args.campaign)
    out_dir = Path(args.out) if args.out else campaign / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    run_dirs = sorted(p.parent for p in campaign.rglob("run_record.json"))
    if not run_dirs:
        print(f"no run_record.json under {campaign}", file=sys.stderr)
        return 2
    runs = []
    for d in run_dirs:
        try:
            runs.append(analyse_run(d))
        except Exception as exc:
            runs.append(dict(condition=json.loads((d / "run_record.json").read_text())
                             .get("condition", "?"),
                             repetition=json.loads((d / "run_record.json").read_text())
                             .get("repetition", -1),
                             run_dir=str(d), valid=False, aborted=False,
                             invalid_reasons=[f"analysis raised: {exc!r}"]))
    runs.sort(key=lambda r: (r["condition"], r["repetition"]))
    agg = aggregate(runs)

    C.save_json(out_dir / "cs03_runs.json", runs)
    C.save_json(out_dir / "cs03_conditions.json", agg)
    tables = write_tables(out_dir, runs, agg)
    plots = [] if args.no_plots else make_plots(campaign, runs, out_dir / "plots")
    C.save_json(out_dir / "cs03_artifacts.json", dict(tables=tables, plots=plots))

    print(f"\nAnalysis written to {out_dir}")
    print(f"{'cond':5} {'valid':>5} {'seam max|da_ref|':>18} {'away max|da_ref|':>18} "
          f"{'peak a_seam':>12} {'peak meas a':>12} {'max track err':>14}")
    for cond in C.CONDITIONS:
        e = agg[cond]
        m = e["metrics"]
        def g(k):
            return f"{m[k]['mean']:.5g}" if k in m else "-"
        print(f"{cond:5} {e['valid_reps']:>5} {g('ref_acc_step_max_seam'):>18} "
              f"{g('ref_acc_step_max_away'):>18} {g('ref_acc_peak_seam'):>12} "
              f"{g('meas_acc_peak_reconstructed'):>12} "
              f"{g('max_abs_tracking_error_rad'):>14}")
    for p in tables + plots:
        print(f"  {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
