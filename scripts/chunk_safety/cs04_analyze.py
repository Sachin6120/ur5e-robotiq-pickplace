#!/usr/bin/env python3
"""CS0.4 analysis: offline, no simulator, no ROS runtime.

Reads a CS0.4 campaign's preserved raw evidence and produces every number
docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md promises, plus the comparison
of each advance prediction against what was measured.

    python3 scripts/chunk_safety/cs04_analyze.py --campaign evidence/cs04_campaign_<ts>

DESIGN RULES, each inherited from CS0.3 for a stated reason:

  * The CSV loaders are CS0.3's (cs03_analyze.load_cs / load_js). CS0.4's
    runner writes CS0.3's exact schema, so the raw data of the two
    milestones are interchangeable and there is one reviewed parser, not two.

  * An EMPTY array loads as None and propagates as missing data. It is never
    read as zero. `error.velocities` is asserted identically zero and then
    EXCLUDED from every metric, because JTC 4.40.1 does not write it for a
    position-only command interface -- it is not evidence of zero velocity
    error.

  * Seams are found by the `reference.time_from_start` RESET, never by
    looking for a discontinuity. A discontinuity-based detector cannot find
    a seam that produces no discontinuity, which is exactly the outcome that
    must stay reportable (contract 2.7).

  * Every seam uses its OWN measured blend duration. A condition-mean would
    smear the one quantity the campaign exists to measure (contract 6.4).

  * |a(0)| is taken PER SEAM before any averaging. Odd and even seams carry
    opposite signs by construction, so a signed average would cancel the
    signal down to |a|/n_seams (contract 6.1, "Seam parity").

  * Predictions are compared to measurements and the residual is reported.
    A prediction that fails is a RESULT, not a failed criterion, and is not
    fixed by changing a condition after the fact (contract 10).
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

import cs03_analyze as A3      # reviewed loaders and window helpers, read-only
import cs04_common as C

N = C.N
MODEL_JOINT = "wrist_3_joint"   # largest displacement; metric tables are
                                # maxima over all six joints


# ==========================================================================
# Per-seam extraction
# ==========================================================================

def _finite(vals):
    return [v for v in vals if v is not None and not _isnan(v)]


def _isnan(v) -> bool:
    try:
        return math.isnan(v)
    except TypeError:
        return True


def seam_samples(cs: dict, publish_sim_s: float) -> int | None:
    """Index of the sample at which the incoming trajectory was ADOPTED.

    Detected by a decrease in reference.time_from_start inside the seam
    window -- the direct replacement marker (contract 2.7). Returns None if
    no reset is present, which is itself reportable and is never silently
    treated as "no seam".
    """
    t = cs["t"]
    tfs = cs["ref_tfs"]
    lo = publish_sim_s - C.SEAM_WINDOW_PRE_S
    hi = publish_sim_s + C.SEAM_WINDOW_POST_S
    for i, ti in enumerate(t):
        if ti < lo or ti > hi or i == 0:
            continue
        if tfs[i] is not None and tfs[i - 1] is not None \
                and tfs[i] < tfs[i - 1] - 1e-9:
            return i
    return None


def analyse_seam(cs: dict, chunk: dict, cond: C.Condition,
                 joint_index: int) -> dict:
    """One seam, on one joint, from preserved data only."""
    t = cs["t"]
    pos = A3.column(cs["ref_p"], joint_index)
    vel = A3.column(cs["ref_v"], joint_index)
    acc = A3.column(cs["ref_a"], joint_index)
    S = chunk["publish_sim_s"]
    m = seam_samples(cs, S)
    if m is None or m < 1:
        return dict(chunk_index=chunk["chunk_index"], usable=False,
                    reason="no reference.time_from_start reset in the seam "
                           "window", publish_sim_s=S)

    # The controller's "before" state is what it last COMMANDED, one control
    # cycle before adoption. The recorded reference at m-1 IS that state.
    t_b, p_b, v_b = t[m - 1], pos[m - 1], vel[m - 1]
    p_1 = chunk["points"][0]["positions"][joint_index]
    v_1 = chunk["points"][0]["velocities"][joint_index]
    # The incoming trajectory's time base is the first sample at which it is
    # sampled; its first point is one chunk sample step after that.
    t_1 = t[m] + chunk["points"][0]["time_from_start_s"]
    dt_eff = t_1 - t_b

    a_pred = (C.cubic_initial_acceleration(p_b, v_b, p_1, v_1, dt_eff)
              if dt_eff > 0 else float("nan"))
    a_obs = acc[m]
    # The earliest sample inside the blend sits one control period in, never
    # at tau = 0, and the blend acceleration is LINEAR in tau. Comparing
    # acc[m] against a(0) therefore understates the seam, and understates it
    # more at small dt -- enough to drag a 1/dt^2 fit from -2.00 to -1.78.
    # Predict a(tau) at this seam's OWN measured offset so the comparison is
    # like for like (contract 6.4).
    tau_sample = t[m] - t_b
    a_pred_at_sample = (C.cubic_acceleration_at(p_b, v_b, p_1, v_1,
                                                dt_eff, tau_sample)
                        if dt_eff > 0 else float("nan"))
    inside = [j for j in range(m, len(t)) if t[j] <= t_1]
    a_obs_exit = acc[inside[-1]] if inside else float("nan")

    # Sampling-rate-independent step magnitude across the adoption sample:
    # the primitive discontinuity measure (contract 5).
    step = (abs(acc[m] - acc[m - 1])
            if acc[m] is not None and acc[m - 1] is not None else float("nan"))

    dadt = ((-12.0 * (p_1 - p_b) / dt_eff ** 3
             + (4.0 * v_b + 2.0 * v_1) / dt_eff ** 2) if dt_eff > 0
            else float("nan"))

    return dict(
        chunk_index=chunk["chunk_index"], usable=True,
        parity="odd" if chunk["chunk_index"] % 2 == 1 else "even",
        publish_sim_s=S, adoption_sim_s=t[m],
        adoption_latency_s=t[m] - S,
        adoption_latency_control_periods=(t[m] - S) / C.CONTROL_PERIOD_S,
        blend_duration_s=dt_eff,
        blend_duration_nominal_s=cond.sample_dt_s,
        blend_samples_inside=len(inside),
        p_before=p_b, v_before=v_b, p_first=p_1, v_first=v_1,
        a_entry_observed=a_obs, a_entry_predicted=a_pred,
        abs_a_entry_observed=abs(a_obs) if a_obs is not None else float("nan"),
        abs_a_entry_predicted=abs(a_pred),
        a_entry_abs_error=(abs(a_pred - a_obs) if a_obs is not None
                           else float("nan")),
        sample_offset_into_blend_s=tau_sample,
        sample_offset_control_periods=tau_sample / C.CONTROL_PERIOD_S,
        a_at_sample_predicted=a_pred_at_sample,
        abs_a_at_sample_predicted=abs(a_pred_at_sample),
        a_at_sample_abs_error=(abs(a_pred_at_sample - a_obs)
                               if a_obs is not None else float("nan")),
        first_sample_decay_factor=(a_pred_at_sample / a_pred
                                   if a_pred not in (None, 0.0)
                                   and not _isnan(a_pred) else float("nan")),
        a_exit_observed=a_obs_exit,
        acc_step_at_adoption=step,
        sensitivity_da_per_ddt_rad_s3=dadt,
        acc_change_per_control_period_rad_s2=(abs(dadt) * C.CONTROL_PERIOD_S
                                              if not _isnan(dadt) else float("nan")),
    )


# ==========================================================================
# Per-run
# ==========================================================================

def analyse_run(run_dir: Path) -> dict:
    record = json.loads((run_dir / "run_record.json").read_text())
    cond = C.condition(record["condition"])
    out: dict = dict(
        run_dir=str(run_dir), condition=cond.name, repetition=record["repetition"],
        role=cond.role, aborted=record.get("aborted", False),
        invalid_reasons=list(record.get("invalid_reasons", [])),
        chunk_period_s=cond.chunk_period_s, sample_dt_s=cond.sample_dt_s,
        eps_pos_rad=cond.eps_pos_rad, seams_expected=cond.n_seams,
    )
    files = record.get("evidence_files")
    if not files:
        out.update(usable=False, reason="no evidence files recorded")
        return out

    cs = A3.load_cs(run_dir / files["controller_state"])
    js = A3.load_js(run_dir / files["joint_states"])
    pub = json.loads((run_dir / files["published_commands"]).read_text())
    t = cs["t"]
    if len(t) < 2:
        out.update(usable=False, reason="fewer than 2 controller_state samples")
        return out

    # ---- field population and the error.velocities trap -------------------
    lens = cs["lengths"]
    pop = {k: sorted({row[k] for row in lens}) for k in (lens[0] if lens else {})}
    err_v_all = [v for row in cs["err_v"] for v in row if v is not None]
    err_v_zero = all(abs(v) == 0.0 for v in err_v_all) if err_v_all else None
    out["field_population_observed_lengths"] = pop
    out["error_velocities_identically_zero"] = err_v_zero
    out["error_velocities_excluded"] = True
    if err_v_zero is False:
        out["invalid_reasons"].append(
            "error.velocities was NOT identically zero -- the CS0.3 "
            "observation that this controller never writes it does not hold "
            "here; stop and reconcile")

    # ---- sampling validity ------------------------------------------------
    duration = t[-1] - t[0]
    gaps = [t[i] - t[i - 1] for i in range(1, len(t))]
    expected = duration * C.CONTROLLER_UPDATE_RATE_HZ
    coverage = len(t) / expected if expected > 0 else float("nan")
    out.update(
        duration_s=duration, controller_state_samples=len(t),
        joint_states_samples=len(js["t"]),
        expected_samples=expected, sample_coverage=coverage,
        max_sim_time_gap_s=max(gaps) if gaps else float("nan"),
        missing_samples=max(0, int(round(expected - len(t)))),
    )
    if coverage < C.MIN_SAMPLE_COVERAGE:
        out["invalid_reasons"].append(
            f"sample coverage {coverage:.3f} below {C.MIN_SAMPLE_COVERAGE}")
    if gaps and max(gaps) > C.MAX_SIM_TIME_GAP_S:
        out["invalid_reasons"].append(
            f"controller_state sim-time gap {max(gaps) * 1e3:.1f} ms above "
            f"{C.MAX_SIM_TIME_GAP_S * 1e3:.0f} ms")

    # ---- seams, every joint; |a| taken per seam before any averaging ------
    chunks = [c for c in pub["chunks"] if c["chunk_index"] >= 1]
    per_joint_seams: dict[str, list] = {}
    for ji, jname in enumerate(C.ARM_JOINTS):
        per_joint_seams[jname] = [analyse_seam(cs, ch, cond, ji) for ch in chunks]
    model_seams = per_joint_seams[MODEL_JOINT]
    usable = [s for s in model_seams if s.get("usable")]

    out["seams_with_reset"] = len(usable)
    out["seams_without_reset"] = len(model_seams) - len(usable)
    if len(usable) != cond.n_seams:
        out["invalid_reasons"].append(
            f"{len(usable)} seams carried a time_from_start reset, expected "
            f"{cond.n_seams}")

    # Maxima over ALL joints, as the contract's metric tables require.
    all_usable = [s for js_ in per_joint_seams.values() for s in js_
                  if s.get("usable")]
    out.update(
        seam_abs_a_max_all_joints=max((s["abs_a_entry_observed"]
                                       for s in all_usable), default=float("nan")),
        seam_acc_step_max_all_joints=max((s["acc_step_at_adoption"]
                                          for s in all_usable
                                          if not _isnan(s["acc_step_at_adoption"])),
                                         default=float("nan")),
    )
    # Model-joint detail, where the prediction comparison lives.
    if usable:
        obs = [s["abs_a_entry_observed"] for s in usable]
        prd = [s["abs_a_entry_predicted"] for s in usable]
        dts = [s["blend_duration_s"] for s in usable]
        lat = [s["adoption_latency_s"] for s in usable]
        out.update(
            model_joint=MODEL_JOINT,
            seam_abs_a_mean=statistics.fmean(obs),
            seam_abs_a_min=min(obs), seam_abs_a_max=max(obs),
            seam_abs_a_median=statistics.median(obs),
            seam_abs_a_stdev=statistics.stdev(obs) if len(obs) > 1 else 0.0,
            seam_abs_a_predicted_mean=statistics.fmean(prd),
            seam_abs_a_abs_error_max=max(abs(o - p) for o, p in zip(obs, prd)),
            seam_signed_a_mean=statistics.fmean(
                [s["a_entry_observed"] for s in usable]),
            blend_duration_mean_s=statistics.fmean(dts),
            blend_duration_min_s=min(dts), blend_duration_max_s=max(dts),
            adoption_latency_mean_s=statistics.fmean(lat),
            adoption_latency_median_s=statistics.median(lat),
            adoption_latency_max_s=max(lat),
            adoption_latency_outliers=[
                dict(chunk_index=s["chunk_index"],
                     latency_s=s["adoption_latency_s"])
                for s in usable
                if s["adoption_latency_s"] > 2 * C.CONTROL_PERIOD_S],
            sensitivity_per_control_period_max=max(
                (s["acc_change_per_control_period_rad_s2"] for s in usable
                 if not _isnan(s["acc_change_per_control_period_rad_s2"])),
                default=float("nan")),
        )

    # ---- away-from-seam reference acceleration, and the artefact floor ----
    seam_times = [s["adoption_sim_s"] for s in usable]
    s_idx, a_idx = A3.split_indices(t, seam_times)
    ji = C.ARM_JOINTS.index(MODEL_JOINT)
    ref_acc = A3.column(cs["ref_a"], ji)
    away_acc = _finite([ref_acc[i] for i in a_idx])
    away_steps = _finite([abs(ref_acc[i] - ref_acc[i - 1]) for i in a_idx if i > 0])
    out.update(
        away_from_seam_samples=len(a_idx), seam_window_samples=len(s_idx),
        away_abs_ref_acc_peak=max((abs(v) for v in away_acc), default=float("nan")),
        away_abs_ref_acc_rms=C.rms(away_acc),
        away_ref_acc_step_peak=max(away_steps, default=float("nan")),
    )

    # Measured response, reconstructed from feedback.velocities (contract 5).
    fb_v = A3.column(cs["fb_v"], ji)
    meas_acc = C.central_diff(t, [v if v is not None else float("nan")
                                  for v in fb_v])
    out["measured_abs_acc_peak"] = C.peak(meas_acc)
    if usable:
        in_seam = set(s_idx)
        out["measured_abs_acc_peak_at_seams"] = C.peak(
            [meas_acc[i] for i in range(len(t)) if i in in_seam])
        out["measured_abs_acc_peak_away"] = C.peak(
            [meas_acc[i] for i in a_idx])

    # ---- carried-over live guards -----------------------------------------
    out.update(
        max_abs_tracking_error_rad=record.get("max_abs_tracking_error_rad"),
        max_abs_measured_vel_rad_s=record.get("max_abs_measured_vel_rad_s"),
        publication_jitter_max_abs_s=record.get("publication_jitter_max_abs_s"),
        publication_jitter_tolerance_s=record.get("publication_jitter_tolerance_s"),
        chunks_published=record.get("chunks_published"),
        chunks_seen_on_wire=record.get("chunks_seen_on_wire"),
        final_posture_max_err_rad=record.get("final_posture_max_err_rad"),
        home_settle_elapsed_s=(record.get("home_settle") or {}).get("elapsed_s"),
        predicted_seam_acc_at_nominal_dt=cond.predicted_seam_acc_rad_s2(),
        per_joint_seams=per_joint_seams,
    )
    if record.get("chunks_published") != record.get("chunks_seen_on_wire"):
        out["invalid_reasons"].append(
            f"{record.get('chunks_published')} chunks published but "
            f"{record.get('chunks_seen_on_wire')} seen on the wire")
    out["usable"] = not out["invalid_reasons"]
    return out


# ==========================================================================
# Aggregation
# ==========================================================================

def aggregate_condition(runs: list[dict]) -> dict:
    """Mean/min/max over the VALID repetitions of one condition, plus the
    repeatability criterion reported against CS0.3's unchanged 25 % target."""
    valid = [r for r in runs if r.get("usable")]
    cond = C.condition(runs[0]["condition"])
    agg = dict(condition=cond.name, role=cond.role,
               chunk_period_s=cond.chunk_period_s,
               sample_dt_s=cond.sample_dt_s, eps_pos_rad=cond.eps_pos_rad,
               seams_expected_per_run=cond.n_seams,
               attempts=len(runs), valid_runs=len(valid))
    if not valid:
        agg["reason"] = "no valid repetitions"
        return agg

    def over(key, fn=statistics.fmean):
        vals = _finite([r.get(key) for r in valid])
        return fn(vals) if vals else float("nan")

    seams = [s for r in valid for s in r.get("per_joint_seams", {})
             .get(MODEL_JOINT, []) if s.get("usable")]
    agg.update(seams_observed=len(seams))

    if seams:
        obs = [s["abs_a_entry_observed"] for s in seams]
        prd = [s["abs_a_entry_predicted"] for s in seams]
        at_sample = [s["abs_a_at_sample_predicted"] for s in seams]
        dts = [s["blend_duration_s"] for s in seams]
        lat = [s["adoption_latency_s"] for s in seams]
        agg.update(
            seam_abs_a_mean=statistics.fmean(obs),
            seam_abs_a_median=statistics.median(obs),
            seam_abs_a_min=min(obs), seam_abs_a_max=max(obs),
            seam_abs_a_stdev=statistics.stdev(obs) if len(obs) > 1 else 0.0,
            seam_abs_a_p10=_quantile(obs, 0.10),
            seam_abs_a_p90=_quantile(obs, 0.90),
            seam_abs_a_predicted_mean=statistics.fmean(prd),
            seam_abs_a_predicted_min=min(prd), seam_abs_a_predicted_max=max(prd),
            model_abs_error_mean=statistics.fmean(
                [abs(o - p) for o, p in zip(obs, prd)]),
            model_abs_error_max=max(abs(o - p) for o, p in zip(obs, prd)),
            model_rel_error_max=_rel_error_or_nan(obs, prd, cond),
            # The like-for-like comparison: a(tau) at each seam's own measured
            # sample offset, against the same sample's observed value.
            seam_abs_a_at_sample_predicted_mean=statistics.fmean(at_sample),
            model_at_sample_abs_error_max=max(
                abs(o - p) for o, p in zip(obs, at_sample)),
            model_at_sample_rel_error_max=_rel_error_or_nan(
                obs, at_sample, cond),
            sample_offset_median_control_periods=statistics.median(
                [s["sample_offset_control_periods"] for s in seams]),
            first_sample_decay_factor_mean=statistics.fmean(
                _finite([s["first_sample_decay_factor"] for s in seams])
                or [float("nan")]),
            blend_duration_mean_s=statistics.fmean(dts),
            blend_duration_min_s=min(dts), blend_duration_max_s=max(dts),
            adoption_latency_median_s=statistics.median(lat),
            adoption_latency_max_s=max(lat),
            adoption_latency_outlier_count=sum(
                1 for v in lat if v > 2 * C.CONTROL_PERIOD_S),
            # Signed mean is reported ONLY to show that it would have
            # cancelled the signal (contract 6.1, "Seam parity"). It is not a
            # metric.
            seam_signed_a_mean_DO_NOT_USE=statistics.fmean(
                [s["a_entry_observed"] for s in seams]),
        )

    # Repeatability: CS0.3's criterion at CS0.3's value, per contract 7.3.
    per_run_peak = _finite([r.get("seam_abs_a_max") for r in valid])
    if per_run_peak and statistics.fmean(per_run_peak) > 0:
        mean = statistics.fmean(per_run_peak)
        spread = (max(per_run_peak) - min(per_run_peak)) / mean
        agg.update(
            repeatability_per_run_peaks=per_run_peak,
            repeatability_spread_over_mean=spread,
            repeatability_target=C.REPEATABILITY_SPREAD_TARGET,
            repeatability_meets_target=spread <= C.REPEATABILITY_SPREAD_TARGET,
        )

    agg.update(
        away_abs_ref_acc_peak=over("away_abs_ref_acc_peak"),
        away_ref_acc_step_peak=over("away_ref_acc_step_peak"),
        measured_abs_acc_peak=over("measured_abs_acc_peak"),
        measured_abs_acc_peak_away=over("measured_abs_acc_peak_away"),
        max_abs_tracking_error_rad=max(
            _finite([r.get("max_abs_tracking_error_rad") for r in valid]),
            default=float("nan")),
        max_abs_measured_vel_rad_s=max(
            _finite([r.get("max_abs_measured_vel_rad_s") for r in valid]),
            default=float("nan")),
        sample_coverage_min=min(
            _finite([r.get("sample_coverage") for r in valid]),
            default=float("nan")),
        max_sim_time_gap_s=max(
            _finite([r.get("max_sim_time_gap_s") for r in valid]),
            default=float("nan")),
        publication_jitter_max_abs_s=max(
            _finite([r.get("publication_jitter_max_abs_s") for r in valid]),
            default=float("nan")),
        home_settle_mean_s=over("home_settle_elapsed_s"),
        home_settle_max_s=max(
            _finite([r.get("home_settle_elapsed_s") for r in valid]),
            default=float("nan")),
        aborted_runs=sum(1 for r in runs if r.get("aborted")),
        predicted_seam_acc_at_nominal_dt=cond.predicted_seam_acc_rad_s2(),
        predicted_seam_acc_at_dt_eff=cond.predicted_seam_acc_rad_s2(
            cond.predicted_dt_eff_s),
    )
    return agg


def _rel_error_or_nan(obs: list[float], pred: list[float],
                      cond: C.Condition) -> float:
    """Max relative model error, or NaN when the signal is the same size as
    the error.

    CS0.3 recorded "(n/m, signal ~ error)" for its A1 rather than printing a
    relative error against a near-zero quantity, and that is the right
    behaviour: for a consistent-chunk condition there is no deterministic
    seam term, so a ratio against it is noise divided by noise. Reported as
    NaN rather than as a large number that looks like a model failure.
    """
    if cond.eps_pos_rad == 0.0:
        return float("nan")
    return max(abs(o - p) / max(o, 1e-9) for o, p in zip(obs, pred))


def _quantile(vals: list[float], q: float) -> float:
    s = sorted(vals)
    if not s:
        return float("nan")
    k = (len(s) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return s[lo] if lo == hi else s[lo] + (s[hi] - s[lo]) * (k - lo)


# ==========================================================================
# The pre-registered tests (contract section 6.2)
# ==========================================================================

def fit_exponent(xs: list[float], ys: list[float]) -> dict:
    """Least squares on log y = c + n log x, with R^2."""
    pts = [(x, y) for x, y in zip(xs, ys) if x > 0 and y > 0]
    if len(pts) < 2:
        return dict(n=float("nan"), c=float("nan"), r2=float("nan"),
                    points=len(pts))
    lx = [math.log(x) for x, _ in pts]
    ly = [math.log(y) for _, y in pts]
    k = len(pts)
    mx, my = sum(lx) / k, sum(ly) / k
    den = sum((v - mx) ** 2 for v in lx)
    n = sum((lx[i] - mx) * (ly[i] - my) for i in range(k)) / den
    c = my - n * mx
    ss_tot = sum((v - my) ** 2 for v in ly)
    ss_res = sum((ly[i] - (c + n * lx[i])) ** 2 for i in range(k))
    return dict(n=n, c=c, r2=(1 - ss_res / ss_tot) if ss_tot > 0 else float("nan"),
                points=k)


def prediction_tests(by_cond: dict) -> dict:
    """Compare every advance prediction with what was measured.

    A prediction that fails is a RESULT (contract 10). Nothing here gates
    the campaign's verdict.
    """
    out: dict = {}

    def have(names):
        return all(n in by_cond and by_cond[n].get("seams_observed")
                   for n in names)

    # -- Prediction 1 & 2: 1/dt^2 across the spacing sweep -----------------
    if have(C.SPACING_SWEEP):
        cs = [by_cond[n] for n in C.SPACING_SWEEP]
        obs = [c["seam_abs_a_mean"] for c in cs]
        out["prediction_1_spacing_sweep"] = [
            dict(condition=c["condition"], nominal_dt_s=c["sample_dt_s"],
                 measured_dt_eff_mean_s=c["blend_duration_mean_s"],
                 predicted_at_nominal=c["predicted_seam_acc_at_nominal_dt"],
                 predicted_at_dt_eff=c["predicted_seam_acc_at_dt_eff"],
                 predicted_per_seam_a0_mean=c["seam_abs_a_predicted_mean"],
                 predicted_per_seam_at_sample_mean=c[
                     "seam_abs_a_at_sample_predicted_mean"],
                 observed_mean=c["seam_abs_a_mean"],
                 observed_min=c["seam_abs_a_min"],
                 observed_max=c["seam_abs_a_max"],
                 first_sample_decay_factor_mean=c[
                     "first_sample_decay_factor_mean"],
                 rel_error_vs_a0=c["model_rel_error_max"],
                 rel_error_vs_at_sample=c["model_at_sample_rel_error_max"])
            for c in cs]
        at_sample = [c["seam_abs_a_at_sample_predicted_mean"] for c in cs]
        effs = [c["blend_duration_mean_s"] for c in cs]
        # Three framings of the same data. Only the third is a like-for-like
        # test of the 1/dt^2 law; the first two are reported because they are
        # what a naive analysis would produce, and the gaps are explainable.
        fit_nom = fit_exponent([c["sample_dt_s"] for c in cs], obs)
        fit_eff = fit_exponent(effs, obs)
        fit_corrected = fit_exponent(
            effs, [o / f for o, f in
                   zip(obs, [c["first_sample_decay_factor_mean"] for c in cs])]
            if all(not _isnan(c["first_sample_decay_factor_mean"])
                   and c["first_sample_decay_factor_mean"] != 0 for c in cs)
            else obs)
        fit_model_at_sample = fit_exponent(effs, at_sample)
        fit_eff_no_b3 = fit_exponent(
            [c["blend_duration_mean_s"] for c in cs if c["condition"] != "B3"],
            [c["seam_abs_a_mean"] for c in cs if c["condition"] != "B3"])
        out["prediction_2_exponent"] = dict(
            predeclared_n_raw_vs_nominal_dt=-1.63,
            predeclared_n_raw_vs_measured_dt_eff=-1.78,
            predeclared_n_blend_offset_corrected=-2.00,
            measured_fit_raw_vs_nominal_dt=fit_nom,
            measured_fit_raw_vs_measured_dt_eff=fit_eff,
            measured_fit_blend_offset_corrected=fit_corrected,
            model_own_exponent_at_first_sample=fit_model_at_sample,
            measured_fit_raw_vs_measured_dt_eff_excluding_B3=fit_eff_no_b3,
            note="THE TEST is the blend-offset-corrected exponent against "
                 "-2.00. The two raw fits are reported because they are what "
                 "a naive analysis gives: the first observable sample sits "
                 "one control period into a linearly-ramping blend, which "
                 "costs 7.7%/18.2%/33.3% at dt_eff = 52/22/12 ms and drags "
                 "the raw exponent to about -1.78. A raw -1.78 is therefore "
                 "CONSISTENT with 1/dt^2, not a falsification of it -- which "
                 "is why all three are reported together. See contract 6.4.",
            deviation_from_minus_two=(abs(fit_corrected["n"] + 2.0)
                                      if not _isnan(fit_corrected["n"])
                                      else float("nan")),
        )

    # -- Prediction 3: the period sweep must NOT change the magnitude ------
    if have(C.PERIOD_SWEEP):
        cs = [by_cond[n] for n in C.PERIOD_SWEEP]
        vals = [c["seam_abs_a_mean"] for c in cs]
        mean = statistics.fmean(vals)
        out["prediction_3_period_independence"] = dict(
            per_condition=[dict(condition=c["condition"],
                                chunk_period_s=c["chunk_period_s"],
                                seams_observed=c["seams_observed"],
                                observed_mean=c["seam_abs_a_mean"]) for c in cs],
            predicted_constant_at_dt_eff=cs[0]["predicted_seam_acc_at_dt_eff"],
            observed_spread_over_mean=((max(vals) - min(vals)) / mean
                                       if mean > 0 else float("nan")),
            seam_count_ratio=(max(c["seams_expected_per_run"] for c in cs)
                              / min(c["seams_expected_per_run"] for c in cs)),
            note="a spread comparable to the 4x change in seam rate would "
                 "falsify the claim that blend geometry and seam rate are "
                 "independent",
        )

    # -- Prediction 4: eps_p linearity at fixed dt -------------------------
    if have(C.EPS_PAIR):
        b3, b7 = by_cond["B3"], by_cond["B7"]
        out["prediction_4_eps_linearity"] = dict(
            predicted_ratio=0.200,
            observed_ratio=(b7["seam_abs_a_mean"]
                            / max(b3["seam_abs_a_mean"], 1e-9)),
            b3_observed_mean=b3["seam_abs_a_mean"],
            b7_observed_mean=b7["seam_abs_a_mean"],
            b3_eps_pos_rad=b3["eps_pos_rad"], b7_eps_pos_rad=b7["eps_pos_rad"],
            note="both conditions share a nominal spacing, so dt cancels out "
                 "of the ratio -- the cleanest single number in the campaign",
        )

    # -- Prediction 5: resolvability against the measured artefact floor ---
    floors = {n: by_cond[n].get("measured_abs_acc_peak")
              for n in C.BASELINES if n in by_cond}
    if floors:
        floor = max(v for v in floors.values() if not _isnan(v))
        out["prediction_5_resolvability"] = dict(
            cs03_reported_floor=4.08,
            cs04_measured_floor_per_baseline=floors,
            cs04_measured_floor_used=floor,
            floor_moved_with_spacing=(
                abs(floors.get("B0b", float("nan")) - floors.get("B0", float("nan")))
                if len(floors) == 2 else None),
            per_condition=[
                dict(condition=n,
                     measured_peak_at_seams=by_cond[n].get(
                         "measured_abs_acc_peak"),
                     ratio_to_floor=(by_cond[n].get("measured_abs_acc_peak",
                                                    float("nan")) / floor
                                     if floor else float("nan")),
                     resolvable=(by_cond[n].get("measured_abs_acc_peak",
                                                float("nan")) > floor))
                for n in C.CONDITIONS if n in by_cond and n not in C.BASELINES],
            note="B0b exists to show whether the floor is a property of the "
                 "measurement chain rather than of the sample spacing",
        )

    # -- Prediction 6: consistent chunks still step ------------------------
    if "B6" in by_cond and by_cond["B6"].get("seams_observed"):
        b6 = by_cond["B6"]
        out["prediction_6_consistent_chunks"] = dict(
            seams_observed=b6["seams_observed"],
            abs_a_mean=b6["seam_abs_a_mean"], abs_a_median=b6["seam_abs_a_median"],
            abs_a_min=b6["seam_abs_a_min"], abs_a_max=b6["seam_abs_a_max"],
            abs_a_stdev=b6.get("seam_abs_a_stdev"),
            abs_a_p10=b6.get("seam_abs_a_p10"), abs_a_p90=b6.get("seam_abs_a_p90"),
            spread_over_mean_across_runs=b6.get("repeatability_spread_over_mean"),
            repeatability_target=C.REPEATABILITY_SPREAD_TARGET,
            meets_repeatability_target=b6.get("repeatability_meets_target"),
            cs03_a1_spread_for_comparison=0.750,
            cs03_a1_seams_for_comparison=15,
            sensitivity_per_control_period_max=b6.get(
                "sensitivity_per_control_period_max"),
            seam_is_nonzero=(b6["seam_abs_a_mean"]
                             > b6.get("away_abs_ref_acc_peak", 0.0)),
            note="CS0.4 predicted only that the seam is NON-ZERO. The spread "
                 "is the measurement, not a prediction, and the 25% "
                 "criterion is reported against it either way.",
        )
        if "B5" in by_cond and by_cond["B5"].get("seams_observed"):
            out["prediction_6_consistent_chunks"]["b5_with_eps_for_contrast"] = \
                by_cond["B5"]["seam_abs_a_mean"]
    return out


# ==========================================================================
# Tables
# ==========================================================================

PER_RUN_COLS = [
    "condition", "repetition", "role", "usable", "aborted",
    "chunk_period_s", "sample_dt_s", "eps_pos_rad",
    "seams_expected", "seams_with_reset", "seams_without_reset",
    "seam_abs_a_mean", "seam_abs_a_min", "seam_abs_a_max",
    "seam_abs_a_predicted_mean", "seam_abs_a_abs_error_max",
    "seam_abs_a_max_all_joints", "seam_acc_step_max_all_joints",
    "blend_duration_mean_s", "blend_duration_min_s", "blend_duration_max_s",
    "adoption_latency_median_s", "adoption_latency_max_s",
    "away_abs_ref_acc_peak", "away_ref_acc_step_peak",
    "measured_abs_acc_peak", "measured_abs_acc_peak_away",
    "max_abs_tracking_error_rad", "max_abs_measured_vel_rad_s",
    "controller_state_samples", "sample_coverage", "max_sim_time_gap_s",
    "missing_samples", "publication_jitter_max_abs_s",
    "publication_jitter_tolerance_s", "chunks_published", "chunks_seen_on_wire",
    "final_posture_max_err_rad", "home_settle_elapsed_s",
    "error_velocities_identically_zero", "invalid_reasons",
]

PER_COND_COLS = [
    "condition", "role", "chunk_period_s", "sample_dt_s", "eps_pos_rad",
    "attempts", "valid_runs", "aborted_runs",
    "seams_expected_per_run", "seams_observed",
    "seam_abs_a_mean", "seam_abs_a_median", "seam_abs_a_min", "seam_abs_a_max",
    "seam_abs_a_stdev", "seam_abs_a_p10", "seam_abs_a_p90",
    "predicted_seam_acc_at_nominal_dt", "predicted_seam_acc_at_dt_eff",
    "seam_abs_a_predicted_mean", "model_abs_error_max", "model_rel_error_max",
    "seam_abs_a_at_sample_predicted_mean", "model_at_sample_abs_error_max",
    "model_at_sample_rel_error_max", "first_sample_decay_factor_mean",
    "sample_offset_median_control_periods",
    "blend_duration_mean_s", "blend_duration_min_s", "blend_duration_max_s",
    "adoption_latency_median_s", "adoption_latency_max_s",
    "adoption_latency_outlier_count",
    "away_abs_ref_acc_peak", "away_ref_acc_step_peak",
    "measured_abs_acc_peak", "measured_abs_acc_peak_away",
    "max_abs_tracking_error_rad", "max_abs_measured_vel_rad_s",
    "sample_coverage_min", "max_sim_time_gap_s",
    "publication_jitter_max_abs_s",
    "repeatability_spread_over_mean", "repeatability_target",
    "repeatability_meets_target",
    "home_settle_mean_s", "home_settle_max_s",
]


def write_csv(path: Path, cols: list[str], rows: list[dict]) -> None:
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in rows:
            out = []
            for c in cols:
                v = r.get(c)
                if isinstance(v, list):
                    v = "; ".join(str(x) for x in v)
                elif isinstance(v, float) and math.isnan(v):
                    v = ""
                elif v is None:
                    v = ""
                out.append(v)
            w.writerow(out)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    campaign = Path(args.campaign)
    out_dir = Path(args.out) if args.out else campaign / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    runs = [analyse_run(p.parent)
            for p in sorted(campaign.rglob("run_record.json"))]
    runs.sort(key=lambda r: (C.CONDITIONS.index(r["condition"])
                             if r["condition"] in C.CONDITIONS else 99,
                             r.get("repetition", 0)))
    by_cond: dict[str, dict] = {}
    for name in C.CONDITIONS:
        rs = [r for r in runs if r["condition"] == name]
        if rs:
            by_cond[name] = aggregate_condition(rs)

    tests = prediction_tests(by_cond)

    # Strip the bulky per-seam detail out of the summary JSON, but keep it in
    # its own file so nothing is lost.
    seam_detail = {f"{r['condition']}_rep{r['repetition']}":
                   r.pop("per_joint_seams", None) for r in runs}

    C.save_json(out_dir / "cs04_per_run_results.json", runs)
    C.save_json(out_dir / "cs04_conditions.json", by_cond)
    C.save_json(out_dir / "cs04_prediction_tests.json", tests)
    C.save_json(out_dir / "cs04_seam_detail.json", seam_detail)
    write_csv(out_dir / "cs04_per_run_results.csv", PER_RUN_COLS, runs)
    write_csv(out_dir / "cs04_per_condition_results.csv", PER_COND_COLS,
              list(by_cond.values()))

    # ---- console summary --------------------------------------------------
    print(f"CS0.4 analysis -> {out_dir}\n")
    print(f"runs analysed: {len(runs)}  "
          f"valid: {sum(1 for r in runs if r.get('usable'))}  "
          f"aborted: {sum(1 for r in runs if r.get('aborted'))}")
    print(f"seams observed: "
          f"{sum(c.get('seams_observed', 0) for c in by_cond.values())}\n")
    print(f"{'cond':5} {'P':>6} {'dt':>6} {'eps':>7} {'valid':>6} {'seams':>6} "
          f"{'|a| mean':>10} {'|a| min':>9} {'|a| max':>9} {'pred':>9} "
          f"{'relerr':>7} {'dt_eff':>8} {'track':>8}")
    for name, c in by_cond.items():
        print(f"{name:5} {str(c['chunk_period_s']):>6} {c['sample_dt_s']:>6.3f} "
              f"{c['eps_pos_rad']:>7.3f} {c['valid_runs']:>6} "
              f"{c.get('seams_observed', 0):>6} "
              f"{c.get('seam_abs_a_mean', float('nan')):>10.4f} "
              f"{c.get('seam_abs_a_min', float('nan')):>9.4f} "
              f"{c.get('seam_abs_a_max', float('nan')):>9.4f} "
              f"{c.get('seam_abs_a_predicted_mean', float('nan')):>9.4f} "
              f"{c.get('model_rel_error_max', float('nan')):>7.1%} "
              f"{c.get('blend_duration_mean_s', float('nan')):>8.5f} "
              f"{c.get('max_abs_tracking_error_rad', float('nan')):>8.5f}")

    p2 = tests.get("prediction_2_exponent")
    if p2:
        print(f"\nPrediction 2 -- fitted exponent of |a| vs dt, three framings:")
        print(f"  raw vs nominal dt        n = "
              f"{p2['measured_fit_raw_vs_nominal_dt']['n']:+.4f} "
              f"(R2 {p2['measured_fit_raw_vs_nominal_dt']['r2']:.4f})  "
              f"predeclared {p2['predeclared_n_raw_vs_nominal_dt']:+.2f}")
        print(f"  raw vs measured dt_eff   n = "
              f"{p2['measured_fit_raw_vs_measured_dt_eff']['n']:+.4f} "
              f"(R2 {p2['measured_fit_raw_vs_measured_dt_eff']['r2']:.4f})  "
              f"predeclared {p2['predeclared_n_raw_vs_measured_dt_eff']:+.2f}")
        print(f"  blend-offset corrected   n = "
              f"{p2['measured_fit_blend_offset_corrected']['n']:+.4f} "
              f"(R2 {p2['measured_fit_blend_offset_corrected']['r2']:.4f})  "
              f"predeclared {p2['predeclared_n_blend_offset_corrected']:+.2f}"
              f"  <-- THE TEST")
        print(f"  model's own at 1st sample n = "
              f"{p2['model_own_exponent_at_first_sample']['n']:+.4f}  "
              f"(what the model itself predicts a first-sample fit yields)")
        print(f"  raw, excluding B3        n = "
              f"{p2['measured_fit_raw_vs_measured_dt_eff_excluding_B3']['n']:+.4f}")
    p3 = tests.get("prediction_3_period_independence")
    if p3:
        print(f"\nPrediction 3 -- period independence: seam magnitude spread "
              f"{p3['observed_spread_over_mean']:.1%} across a "
              f"{p3['seam_count_ratio']:.1f}x change in seam rate")
    p4 = tests.get("prediction_4_eps_linearity")
    if p4:
        print(f"Prediction 4 -- B7/B3 ratio: observed "
              f"{p4['observed_ratio']:.4f} vs predicted "
              f"{p4['predicted_ratio']:.3f}")
    p6 = tests.get("prediction_6_consistent_chunks")
    if p6:
        print(f"Prediction 6 -- B6 consistent chunks: {p6['seams_observed']} "
              f"seams, |a| mean {p6['abs_a_mean']:.4f}, median "
              f"{p6['abs_a_median']:.4f}, range {p6['abs_a_min']:.4f}.."
              f"{p6['abs_a_max']:.4f}, nonzero={p6['seam_is_nonzero']}, "
              f"25% criterion met={p6['meets_repeatability_target']}")

    print("\nRepeatability (CS0.3's 25% criterion, reported not gated):")
    for name, c in by_cond.items():
        if "repeatability_spread_over_mean" not in c:
            continue
        print(f"  {name:5} spread {c['repeatability_spread_over_mean']:>7.1%}  "
              f"{'MET' if c['repeatability_meets_target'] else 'NOT MET'}")

    bad = [r for r in runs if not r.get("usable")]
    if bad:
        print(f"\n{len(bad)} run(s) recorded INVALID:")
        for r in bad:
            print(f"  {r['condition']} rep{r.get('repetition')}: "
                  f"{r.get('invalid_reasons') or r.get('reason')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
