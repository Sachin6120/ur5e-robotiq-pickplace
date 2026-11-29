#!/usr/bin/env python3
"""CS0.4 PRIMARY -- offline analysis of a streaming campaign (S0-S3).

NO SIMULATOR, NO ROS. Reads only what cs04_stream_run_condition.py recorded,
so it is re-runnable on preserved evidence and a reanalysis never needs a
rerun. Identical processing for all four conditions: a difference between
conditions is a difference in the data and not in the code path.

WHAT IT MEASURES (contract sections 6.3, 6.4, and the campaign's own list)
    1. ACTUAL trajectory publication frequency -- from the recorded publish
       sim times, never from the configured rate.
    2. Controller command adoption and replacement -- every message's
       `reference.time_from_start` reset, its adoption latency, and whether
       the count matches the number published.
    3. The EFFECTIVE first-point interpolation interval -- the blend window
       the controller actually interpolated across, measured per seam. This is
       the LOOKAHEAD, not the waypoint spacing (contract section 0).
    4. Reference and measured joint velocities.
    5. Reference acceleration and the braking envelope.
    6. Tracking error and endpoint error.
    7. Publication gaps and jitter, as a distribution with p50/p95/p99.
    8. Watchdog activation latency.
    9. Stopping time, stopping displacement and physical settling.

AND IT SEPARATES ACTIVE BRAKING FROM PASSIVE BRAKE-TAIL EXECUTION
    These are two different safety layers and conflating them would overclaim
    the architecture (see `brake_attribution` below and section 5 of the
    contract). The analyser decides between them from MEASURED data -- the
    controller's own `reference.time_from_start` at the moment the stop was
    adopted -- and never from which layer was supposed to act.

    It also reports `passive_publisher_loss_qualified` as FALSE on every run,
    unconditionally. S3 stops the UPSTREAM POLICY, so the watchdog trips and
    the ACTIVE stop executes; the publisher itself keeps running throughout.
    Nothing in this matrix demonstrates the passive layer, and a passive claim
    requires its own separately declared test.

ONE REUSE THAT WOULD HAVE BEEN WRONG, AND IS NOT MADE
    cs04_analyze.seam_samples() finds a seam by searching a window of
    [-0.020, +0.080] s around a publication (cs03_common.SEAM_WINDOW_*). That
    is correct for the supplementary campaign, whose chunk period is 0.25 s or
    more. At the primary matrix's publication intervals -- 0.020 s at S1 and
    0.010 s at S2 -- a 0.100 s window spans five to ten publications, so the
    same reset would be attributed to every message in the window and the
    adoption count would be meaningless. This module therefore brackets each
    message's search by the NEXT message's publication instead, and asserts
    the brackets are disjoint. The loaders and column helpers are reused
    unchanged; the windowing is not.

Usage:
    python3 scripts/chunk_safety/cs04_stream_analyze.py \
        --campaign evidence/cs04_stream_campaign_<ts>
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

import cs03_analyze as A3      # reviewed CSV loaders and column helpers
import cs04_common as C
import cs04_stream_adapter as A

N = C.N

# The latest a message may be adopted and still be attributed to it. Two
# control periods is contract section 6.3's adoption bound; the bracket is
# generous at four so a LATE adoption is measured and attributed rather than
# dropped as "no reset", which would silently turn a timing finding into a
# missing-seam finding.
ADOPTION_BRACKET_PAD_S = 4.0 * C.CONTROL_PERIOD_S

# --------------------------------------------------------------------------
# THE ADOPTION-LATENCY ACCEPTANCE RULE (contract section 6.3).
#
# Fixed here, before any run, so it cannot be chosen to suit the answer.
#
# `ADOPTION_LATENCY_BOUND_S` = 2 control periods = 4 ms. It is not arbitrary:
# a publication cannot be adopted before the controller's next update (1
# period), and the adoption is not OBSERVABLE until the next recorded
# controller_state sample (a second period at the measured 500 Hz). 4 ms is
# therefore the floor of what this telemetry can resolve, not a tolerance.
#
# A latency ABOVE 4 ms is an OUTLIER and is decided by this rule, not by
# judgement after the fact:
#
#   ATTRIBUTED TO SAMPLING  iff  L - CONTROL_PERIOD_S <= gap
#       where `gap` = t[m] - t[m-1], the ACTUAL spacing of the two recorded
#       samples that bracket the reset. If the stream was not sampled during
#       the interval in which the controller adopted, the excess is an
#       artefact of WHEN THE TELEMETRY WAS TAKEN and the controller's own
#       behaviour is not implicated. The gap is measured per adoption, never
#       assumed from the nominal rate.
#
#   UNATTRIBUTED            otherwise
#       The samples were there and the adoption still arrived late. That is a
#       controller-side delay and is a finding.
#
# ACCEPTANCE (both required, evaluated per condition):
#   1. ZERO unattributed outliers.
#   2. NO adoption latency above `ADOPTION_LATENCY_CEILING_S`, whatever its
#      attribution. A sampling gap explains why a late adoption was not seen
#      sooner; it does not make an arbitrarily late adoption acceptable, and
#      a ceiling that attribution can lift is not a ceiling.
#
# The ceiling is 5 control periods = 10 ms: a DELIBERATELY SELECTED
# threshold, chosen as half of S1's 20 ms publication interval so that an
# adoption always lands inside the publication that produced it. It is not a
# measured quantity and nothing in CS0.3 predicts it.
#
# What this rule replaces: an earlier revision accepted the latency criterion
# when `adoption_latency_outlier_count == 0 OR adoption_latency_max_s is not
# None`. The second clause is true whenever any adoption was recorded at all,
# so the criterion could not fail -- a gate that passes unconditionally is
# worse than no gate, because it reports as evidence. Found by auditing the
# gate against its own stated text ("within bound or attributed"), which the
# implementation did not enforce.
ADOPTION_LATENCY_BOUND_S = 2.0 * C.CONTROL_PERIOD_S     # 0.004 s, resolution
A_LAT_BOUND_S = ADOPTION_LATENCY_BOUND_S                # short alias, same object
ADOPTION_LATENCY_CEILING_S = 5.0 * C.CONTROL_PERIOD_S   # 0.010 s, SELECTED


def classify_adoption_latency(latency_s: float,
                              sample_gap_s: float) -> dict:
    """The acceptance rule above, as ONE pure function.

    It is a separate function precisely so the rule can be tested directly on
    chosen (latency, gap) pairs instead of only through a whole synthetic
    campaign -- the vacuous predicate this replaced survived because nothing
    ever evaluated it on an input that should have failed.
    """
    over_bound = latency_s > ADOPTION_LATENCY_BOUND_S
    attributed = (latency_s - C.CONTROL_PERIOD_S) <= sample_gap_s + 1e-12
    over_ceiling = latency_s > ADOPTION_LATENCY_CEILING_S
    # The test above is algebraically `latency - gap <= CONTROL_PERIOD_S`, and
    # `latency - gap` is exactly `t[m-1] - S`: how long after publication the
    # LAST SAMPLE THAT STILL SHOWED NO RESET was taken. That is the smallest
    # controller-side delay the data admits -- the controller cannot have
    # adopted before it -- so the rule reads, in plain terms: the reset was
    # absent one control period after publication and present at the next
    # recorded sample. Everything beyond that is unobservability.
    #
    # Reported per adoption because it is the number a live finding needs. If
    # the campaign shows a SYSTEMATIC implied delay above one control period,
    # that is a transport/scheduling measurement to report with its value,
    # not an unexplained gate failure.
    return dict(
        over_bound=over_bound,
        attributed_to_sampling=attributed,
        implied_controller_delay_s=max(0.0, latency_s - sample_gap_s),
        controller_delay_allowance_s=C.CONTROL_PERIOD_S,
        unattributed=bool(over_bound and not attributed),
        over_ceiling=over_ceiling,
        accepted=not (over_bound and not attributed) and not over_ceiling,
    )


# ==========================================================================
# Small helpers
# ==========================================================================

def _isnan(v) -> bool:
    try:
        return math.isnan(v)
    except TypeError:
        return True


def _finite(vals) -> list[float]:
    return [v for v in vals if v is not None and not _isnan(v)]


def quantile(vals: list[float], q: float) -> float:
    """Linear-interpolated quantile. Nearest-rank at the ends.

    Written out rather than taken from statistics.quantiles() because p99 of
    a 500-element sample is needed exactly and reproducibly, and because the
    jitter gate at S2 turns on it.
    """
    xs = sorted(_finite(vals))
    if not xs:
        return float("nan")
    if len(xs) == 1:
        return xs[0]
    pos = q * (len(xs) - 1)
    lo = int(math.floor(pos))
    hi = min(len(xs) - 1, lo + 1)
    frac = pos - lo
    return xs[lo] + frac * (xs[hi] - xs[lo])


def _stats(vals: list[float], prefix: str) -> dict:
    xs = _finite(vals)
    if not xs:
        return {f"{prefix}_n": 0}
    return {
        f"{prefix}_n": len(xs),
        f"{prefix}_mean": statistics.fmean(xs),
        f"{prefix}_median": statistics.median(xs),
        f"{prefix}_min": min(xs),
        f"{prefix}_max": max(xs),
        f"{prefix}_p95": quantile(xs, 0.95),
        f"{prefix}_p99": quantile(xs, 0.99),
        f"{prefix}_stdev": statistics.stdev(xs) if len(xs) > 1 else 0.0,
    }


# ==========================================================================
# 1. Adoption and replacement -- the direct marker, correctly bracketed
# ==========================================================================

def reset_indices(cs: dict) -> list[int]:
    """Every sample index at which `reference.time_from_start` DECREASED.

    A reset is the direct, always-present marker of trajectory replacement
    (CS0.3 amendment A1): it does not require the seam to produce a
    discontinuity, which matters because this architecture PREDICTS that its
    seams produce none (contract Prediction 1). Inferring replacement from a
    discontinuity would find nothing and report it as "no replacement".

    Computed ONCE per run. A per-message scan of the whole stream would be
    O(messages x samples), which is 1001 x ~5750 at condition S2.
    """
    t = cs["t"]
    tfs = cs["ref_tfs"]
    out: list[int] = []
    for i in range(1, len(t)):
        if tfs[i] is not None and tfs[i - 1] is not None \
                and tfs[i] < tfs[i - 1] - 1e-9:
            out.append(i)
    return out


def adoption_index(cs: dict, t_from: float, t_to: float,
                   resets: list[int] | None = None) -> int | None:
    """Index of the first `reference.time_from_start` RESET in [t_from, t_to).

    Returns None when no reset is present in the bracket, which is itself
    reportable and is never silently treated as "no seam".

    `resets` is the precomputed index list; it is recomputed when omitted so
    the function stands alone for a single lookup.
    """
    t = cs["t"]
    if resets is None:
        resets = reset_indices(cs)
    for i in resets:
        if t[i] < t_from:
            continue
        if t[i] >= t_to:
            return None
        return i
    return None


def analyse_adoptions(cs: dict, published: list[dict],
                      cfg: A.StreamConfig) -> dict:
    """One record per published message: was it adopted, when, and how.

    The effective blend window is measured here, per seam, and it is the
    quantity contract section 0 is about. The controller blends from the state
    it last COMMANDED -- the recorded `reference` sample one control period
    before adoption -- to the incoming message's first point, which sits
    `lookahead` after the message's own time base. So

        dt_eff = (t[m] + first_time_from_start) - t[m-1]

    which is the LOOKAHEAD plus one control period, NOT the waypoint spacing.
    Seam acceleration scales as 1/dt_eff^2, so recording the wrong one here
    would mispredict the seam by a factor of 100 at this configuration.
    """
    t = cs["t"]
    recs: list[dict] = []
    overlapping = 0
    prev_bracket_end = None
    # Hoisted out of the per-message loop: at S2 this is 1001 messages, and
    # extracting six 5750-element columns inside the loop would be ~34 million
    # operations to compute a handful of maxima.
    resets = reset_indices(cs)
    cursor = 0
    ref_a_cols = [A3.column(cs["ref_a"], ji) for ji in range(N)]

    for k, msg in enumerate(published):
        S = msg["publish_sim_s"]
        nxt = published[k + 1]["publish_sim_s"] if k + 1 < len(published) else None
        # Bracket: this publication up to the next one, padded by the adoption
        # allowance. Clamped so brackets never overlap, which is what makes the
        # attribution one-to-one.
        hi = (nxt if nxt is not None else S + cfg.message_duration_s)
        hi = hi + ADOPTION_BRACKET_PAD_S if nxt is None else hi
        if prev_bracket_end is not None and S < prev_bracket_end - 1e-12:
            overlapping += 1
        prev_bracket_end = hi

        # Monotonic cursor over the precomputed resets: each bracket starts
        # where the previous one ended, so the whole pass is O(samples +
        # messages) rather than O(samples x messages).
        while cursor < len(resets) and t[resets[cursor]] < S:
            cursor += 1
        m = None
        if cursor < len(resets) and t[resets[cursor]] < hi:
            m = resets[cursor]
            cursor += 1
        if m is None or m < 1:
            recs.append(dict(seq=msg["seq"], kind=msg["kind"], usable=False,
                             publish_sim_s=S, bracket_end_sim_s=hi,
                             reason="no reference.time_from_start reset in the "
                                    "bracket [publication, next publication)"))
            continue

        t_b = t[m - 1]
        t_1 = t[m] + msg["first_time_from_start_s"]
        dt_eff = t_1 - t_b
        lat_s = t[m] - S
        # The ACTUAL spacing of the two samples that bracket this reset. The
        # attribution rule uses this measured gap, never the nominal 500 Hz.
        gap_s = t[m] - t[m - 1]
        cls = classify_adoption_latency(lat_s, gap_s)
        over_bound = cls["over_bound"]
        attributed = cls["attributed_to_sampling"]
        rec = dict(
            seq=msg["seq"], kind=msg["kind"], usable=True,
            publish_sim_s=S, bracket_end_sim_s=hi,
            adoption_sim_s=t[m],
            adoption_latency_s=lat_s,
            adoption_latency_control_periods=lat_s / C.CONTROL_PERIOD_S,
            adoption_sample_gap_s=gap_s,
            adoption_latency_over_bound=over_bound,
            # Only meaningful for an outlier; recorded for every adoption so
            # the rule can be re-evaluated from the per-message rows alone.
            adoption_latency_attributed_to_sampling=attributed,
            adoption_latency_unattributed=cls["unattributed"],
            adoption_implied_controller_delay_s=cls[
                "implied_controller_delay_s"],
            adoption_latency_over_ceiling=cls["over_ceiling"],
            blend_window_effective_s=dt_eff,
            blend_window_configured_s=cfg.blend_window_s,
            blend_window_is="the LOOKAHEAD, not the waypoint spacing",
            blend_window_excess_over_lookahead_s=dt_eff - cfg.lookahead_s,
            ref_tfs_before=cs["ref_tfs"][m - 1],
            ref_tfs_after=cs["ref_tfs"][m],
        )
        # Seam acceleration content, per joint, from the controller's own
        # reference.accelerations: the step across the adoption sample. This is
        # the sampling-rate-independent discontinuity measure CS0.3 used.
        steps = []
        mags = []
        for ji in range(N):
            a = ref_a_cols[ji]
            if a[m] is not None and a[m - 1] is not None:
                steps.append(abs(a[m] - a[m - 1]))
            if a[m] is not None:
                mags.append(abs(a[m]))
            rec[f"abs_ref_acc_at_adoption_{C.ARM_JOINTS[ji]}"] = (
                abs(a[m]) if a[m] is not None else float("nan"))
        rec["seam_acc_step_max_all_joints"] = max(steps) if steps else float("nan")
        rec["seam_abs_acc_max_all_joints"] = max(mags) if mags else float("nan")
        recs.append(rec)

    usable = [r for r in recs if r.get("usable")]
    lat = [r["adoption_latency_s"] for r in usable]
    # THE BLEND WINDOW IS AVERAGED OVER TRACK/WHOLE MESSAGES ONLY.
    #
    # A STOP message's first point sits at `stop_lookahead` (0.020 s), not at
    # `lookahead` (0.100 s) -- deliberately, by inequality I12, so the stop is
    # adopted at least as promptly as a track message. Averaging the two kinds
    # together produces a figure that is neither: at S3 one stop among 269
    # track messages drags the mean from 0.102 s to 0.1017 s, which would read
    # as a small unexplained discrepancy in the one quantity contract
    # section 0 exists to keep straight. The stop's own window is reported
    # separately instead.
    tracking = [r for r in usable if r["kind"] != A.KIND_STOP]
    dte = [r["blend_window_effective_s"] for r in tracking]
    stop_dte = [r["blend_window_effective_s"] for r in usable
                if r["kind"] == A.KIND_STOP]
    seam_steps = _finite([r["seam_acc_step_max_all_joints"] for r in usable])
    seam_abs = _finite([r["seam_abs_acc_max_all_joints"] for r in usable])

    # THE FIRST MESSAGE IS A SPECIAL CASE, AND THE CONTRACT ALREADY SAYS SO.
    #
    # Section 6.3's gate is "seams carrying a reset EQUALS messages published
    # MINUS ONE", not "equals messages published". The first streamed message
    # replaces whatever the controller was holding after the homing move and
    # the quiescent window. Whether that produces a `time_from_start` DECREASE
    # depends on something this repository has not measured: whether
    # joint_trajectory_controller holds the finished home trajectory's final
    # time_from_start or zeroes it when idle. If it zeroes it, the first
    # message's adoption is an increase and no reset is detectable.
    #
    # So a missing reset on the FIRST message is RECORDED as an observation
    # about the controller, and a missing reset on any LATER message
    # invalidates the run. Requiring all N would have failed a legitimate run
    # on an unmeasured assumption; requiring N-1 is the gate that was frozen.
    missing = [r for r in recs if not r.get("usable")]
    first_seq = published[0]["seq"] if published else None
    missing_later = [r for r in missing if r["seq"] != first_seq]

    out = dict(
        messages_published=len(published),
        adoptions_with_reset=len(usable),
        adoptions_without_reset=len(recs) - len(usable),
        first_message_reset_present=(
            None if first_seq is None
            else all(r["seq"] != first_seq for r in missing)),
        adoptions_without_reset_excluding_first=len(missing_later),
        missing_reset_seqs=[r["seq"] for r in missing][:25],
        seam_definition=("inter-message replacement. The first adoption "
                         "replaces the home/idle trajectory and is not an "
                         "inter-message seam, so section 6.3's gate is "
                         "messages_published - 1"),
        brackets_overlapping=overlapping,
        seams_expected=max(0, len(published) - 1),
        adoption_latency_bound_s=ADOPTION_LATENCY_BOUND_S,
        adoption_latency_ceiling_s=ADOPTION_LATENCY_CEILING_S,
        adoption_latency_acceptance_rule=(
            "an adoption latency above the 0.004 s bound is ATTRIBUTED to "
            "telemetry sampling iff (latency - 0.002 s) <= the measured gap "
            "between the two controller_state samples bracketing the reset; "
            "ACCEPT iff zero unattributed outliers AND no latency above the "
            "0.010 s selected ceiling, whatever its attribution"),
        adoption_latency_outliers=[
            dict(seq=r["seq"], latency_s=r["adoption_latency_s"],
                 sample_gap_s=r["adoption_sample_gap_s"],
                 attributed_to_sampling=r[
                     "adoption_latency_attributed_to_sampling"])
            for r in usable if r["adoption_latency_over_bound"]][:25],
        adoption_latency_outlier_count=sum(
            1 for r in usable if r["adoption_latency_over_bound"]),
        adoption_latency_unattributed_outliers=[
            dict(seq=r["seq"], latency_s=r["adoption_latency_s"],
                 sample_gap_s=r["adoption_sample_gap_s"],
                 implied_controller_delay_s=r[
                     "adoption_implied_controller_delay_s"],
                 allowance_s=C.CONTROL_PERIOD_S)
            for r in usable if r["adoption_latency_unattributed"]][:25],
        adoption_implied_controller_delay_max_s=max(
            (r["adoption_implied_controller_delay_s"] for r in usable),
            default=None),
        adoption_latency_unattributed_count=sum(
            1 for r in usable if r["adoption_latency_unattributed"]),
        adoption_latency_over_ceiling_count=sum(
            1 for r in usable if r["adoption_latency_over_ceiling"]),
        adoption_latency_accepted=(
            sum(1 for r in usable if r["adoption_latency_unattributed"]) == 0
            and sum(1 for r in usable
                    if r["adoption_latency_over_ceiling"]) == 0),
        max_seam_abs_acc_rad_s2=max(seam_abs, default=float("nan")),
        max_seam_acc_step_rad_s2=max(seam_steps, default=float("nan")),
        blend_window_configured_lookahead_s=cfg.lookahead_s,
        blend_window_configured_stop_lookahead_s=cfg.stop_lookahead_s,
        stop_blend_window_effective_s=(stop_dte[0] if stop_dte else None),
        blend_window_averaged_over="TRACK and UNINTERRUPTED messages only; a "
                                   "STOP message's first point sits at "
                                   "stop_lookahead by design (I12)",
        per_message=recs,
    )
    out.update(_stats(lat, "adoption_latency_s"))
    out.update(_stats(dte, "blend_window_effective_s"))
    out.update(_stats(seam_steps, "seam_acc_step_rad_s2"))
    out.update(_stats(seam_abs, "seam_abs_acc_rad_s2"))
    return out


# ==========================================================================
# 2. Publication frequency, gaps and jitter -- measured, not configured
# ==========================================================================

def analyse_publication(record: dict, published: list[dict],
                        loopback: list[dict], cfg: A.StreamConfig) -> dict:
    """Actual publication frequency, the interval distribution, and jitter.

    Frequency is computed from the recorded publish sim times. It is never
    taken from cfg.pub_rate_hz: the configured rate is what was asked for, and
    the whole point of measuring is that the two can differ.
    """
    track = [m for m in published if m["kind"] == A.KIND_TRACK]
    sims = [m["publish_sim_s"] for m in track]
    walls = [m["publish_wall_monotonic_s"] for m in track]
    sim_iv = [sims[i] - sims[i - 1] for i in range(1, len(sims))]
    wall_iv = [walls[i] - walls[i - 1] for i in range(1, len(walls))]
    jit = [abs(p["jitter_s"]) for p in record.get("publication_timing", [])]
    signed_jit = [p["jitter_s"] for p in record.get("publication_timing", [])]

    span = (sims[-1] - sims[0]) if len(sims) > 1 else 0.0
    measured_hz = ((len(sims) - 1) / span) if span > 0 else float("nan")
    tol = cfg.jitter_tolerance_s()

    # A publication GAP is an interval materially longer than the configured
    # one. The threshold is the configured interval plus its own jitter gate,
    # so a gap is a slot that was actually missed and not merely a late one.
    gap_threshold = (cfg.t_pub_s + tol) if cfg.t_pub_s else float("inf")
    gaps = [dict(index=i + 1, interval_s=v) for i, v in enumerate(sim_iv)
            if v > gap_threshold]

    out = dict(
        messages_published=len(published),
        track_messages=len(track),
        messages_seen_on_wire=len(loopback),
        wire_matches_published=(len(published) == len(loopback)),
        configured_t_pub_s=cfg.t_pub_s,
        configured_pub_rate_hz=cfg.pub_rate_hz,
        measured_pub_rate_hz=measured_hz,
        measured_rate_error_hz=(measured_hz - cfg.pub_rate_hz
                                if cfg.pub_rate_hz and not _isnan(measured_hz)
                                else None),
        publication_span_sim_s=span,
        jitter_tolerance_s=tol,
        jitter_p99_s=quantile(jit, 0.99),
        jitter_p99_within_gate=(quantile(jit, 0.99) <= tol
                                if jit else None),
        jitter_max_abs_s=max(jit, default=0.0),
        jitter_signed_mean_s=statistics.fmean(signed_jit) if signed_jit else None,
        gap_threshold_s=gap_threshold,
        publication_gaps=gaps[:25],
        publication_gap_count=len(gaps),
        slots_skipped=record.get("publication_slots_skipped"),
        # The lookahead is what absorbs late publication, so the realised
        # worst jitter is reported AS A FRACTION of it: contract Prediction 3
        # is that jitter degrades seam quality long before it threatens the
        # motion, and this is the quantity that claim is about.
        worst_jitter_as_fraction_of_lookahead=(
            max(jit, default=0.0) / cfg.lookahead_s),
    )
    out.update(_stats(jit, "jitter_abs_s"))
    out.update(_stats(sim_iv, "interval_sim_s"))
    out.update(_stats(wall_iv, "interval_wall_s"))
    return out


# ==========================================================================
# 3. Velocities, accelerations and tracking
# ==========================================================================

def analyse_motion(cs: dict, js: dict, record: dict) -> dict:
    """Reference and measured velocity, reference acceleration, tracking.

    Measured acceleration is RECONSTRUCTED by central difference from
    feedback.velocities, the same estimator CS0.3 and the supplementary
    campaign use, so the three milestones' acceleration numbers are
    comparable. `error.velocities` is asserted identically zero and excluded,
    which is CS0.3's observation re-checked rather than assumed.
    """
    t = cs["t"]
    out: dict = {}

    ref_v_peak = 0.0
    meas_v_peak = 0.0
    ref_a_peak = 0.0
    meas_a_peak = 0.0
    for ji in range(N):
        rv = _finite(A3.column(cs["ref_v"], ji))
        ra = _finite(A3.column(cs["ref_a"], ji))
        fv = A3.column(cs["fb_v"], ji)
        ref_v_peak = max(ref_v_peak, max((abs(x) for x in rv), default=0.0))
        ref_a_peak = max(ref_a_peak, max((abs(x) for x in ra), default=0.0))
        meas_v_peak = max(meas_v_peak,
                          max((abs(x) for x in _finite(fv)), default=0.0))
        acc = C.central_diff(t, [x if x is not None else float("nan")
                                 for x in fv])
        meas_a_peak = max(meas_a_peak, C.peak(acc))

    js_v_peak = 0.0
    for ji in range(N):
        mv = _finite(A3.column(js["vel"], ji))
        js_v_peak = max(js_v_peak, max((abs(x) for x in mv), default=0.0))

    out.update(
        peak_abs_ref_vel_rad_s=ref_v_peak,
        peak_abs_ref_acc_rad_s2=ref_a_peak,
        peak_abs_measured_vel_controller_state_rad_s=meas_v_peak,
        peak_abs_measured_vel_joint_states_rad_s=js_v_peak,
        peak_abs_measured_acc_rad_s2=meas_a_peak,
        joint_vel_limit_rad_s=A.JOINT_VEL_LIMIT_RAD_S,
        peak_ref_vel_fraction_of_limit=ref_v_peak / A.JOINT_VEL_LIMIT_RAD_S,
        abort_meas_vel_primary_rad_s=record.get("abort_meas_vel_primary_rad_s"),
        abort_ref_vel_primary_rad_s=record.get("abort_ref_vel_primary_rad_s"),
        abort_vel_arms=record.get("abort_vel_arms"),
        # The live runner aborts on BOTH arms of the 0.5 rad/s primary
        # threshold. These two flags re-derive the same conclusion OFFLINE,
        # from the recorded controller_state and joint_states streams, so the
        # bound is confirmed from evidence and not only from the fact that the
        # run did not abort. `peak_abs_ref_vel_rad_s` is the controller's own
        # `reference.velocities`; the measured peak is taken as the worse of
        # the two independent measured sources.
        primary_vel_abort_threshold_rad_s=record.get(
            "abort_ref_vel_primary_rad_s"),
        reference_vel_within_primary_abort=(
            None if record.get("abort_ref_vel_primary_rad_s") is None
            else ref_v_peak <= record["abort_ref_vel_primary_rad_s"]),
        measured_vel_within_primary_abort=(
            None if record.get("abort_meas_vel_primary_rad_s") is None
            else max(meas_v_peak, js_v_peak)
            <= record["abort_meas_vel_primary_rad_s"]),
        reference_vel_unavailable_samples=record.get(
            "reference_vel_unavailable_samples"),
        abort_meas_vel_backstop_rad_s=record.get("abort_meas_vel_backstop_rad_s"),
        max_abs_tracking_error_rad=record.get("max_abs_tracking_error_rad"),
        max_abs_tracking_error_joint=record.get("max_abs_tracking_error_joint"),
        abort_tracking_err_rad=record.get("abort_tracking_err_rad"),
        endpoint_error_rad=record.get("final_posture_max_err_rad"),
        endpoint_judged=record.get("final_posture_judged"),
        endpoint_within_goal_tol=record.get("final_posture_within_goal_tol"),
    )

    # The error.velocities trap, re-checked live every run.
    err_v_all = [v for row in cs["err_v"] for v in row if v is not None]
    out["error_velocities_identically_zero"] = (
        all(abs(v) == 0.0 for v in err_v_all) if err_v_all else None)
    out["error_velocities_excluded"] = True
    return out


# ==========================================================================
# 4. The stop: watchdog latency, braking envelope, settling -- and WHICH
#    layer actually braked.
# ==========================================================================

def analyse_stop(cs: dict, js: dict, record: dict, published: list[dict],
                 upstream: list[dict], cfg: A.StreamConfig) -> dict:
    """Everything about the stop, with the two brake layers kept apart.

    THE DISTINCTION THIS FUNCTION EXISTS FOR (contract section 5.1):

      ACTIVE braking   the watchdog tripped and ONE stop message was
                       published. The deceleration executed is the stop
                       message's own brake.
      PASSIVE braking  nobody published anything. The controller ran out the
                       brake tail that every TRACK message already carries,
                       with no watchdog involvement.

    S3 stops the UPSTREAM POLICY, not the publisher. The adapter keeps
    publishing right up to the trip, so S3 exercises the ACTIVE layer. Whether
    the PASSIVE layer works is a different question about a different failure,
    and this function reports `passive_publisher_loss_qualified = False`
    unconditionally rather than letting an active result stand in for it.

    The attribution is decided from measured data: the controller's own
    `reference.time_from_start` at the instant the stop was adopted. If that
    value is still below `lookahead + track_horizon`, the last TRACK message's
    brake tail had NOT been entered, so the stop was purely active, and the
    difference is inequality I5's realised margin.
    """
    out: dict = dict(
        tripped=record.get("tripped", False),
        trip_state=record.get("trip_state"),
        trip_sim_s=record.get("trip_sim_s"),
        trip_motion_t_s=record.get("trip_motion_t_s"),
        stop_published_sim_s=record.get("stop_published_sim_s"),
        stop_messages=record.get("messages_stop", 0),
        messages_published_after_trip=record.get("messages_published_after_trip"),
        post_trip_silence_watch=record.get("post_trip_silence_watch"),
        stale_timeout_s=cfg.stale_timeout_s,
        watchdog_tick_s=cfg.watchdog_tick_s,
        stop_ramp_s=cfg.stop_ramp_s,
        stop_lookahead_s=cfg.stop_lookahead_s,
        brake_budget_rad_s2=cfg.a_stop_budget_rad_s2,
        acc_convention_rad_s2=A.JOINT_ACC_CONVENTION_RAD_S2,
        acc_convention_is_measured=False,
        # Reported on EVERY run, including the ones that never trip.
        passive_publisher_loss_qualified=False,
        passive_publisher_loss_note=(
            "S3 stops the upstream POLICY, so the watchdog trips and the "
            "ACTIVE stop executes while the publisher keeps running. Nothing "
            "in the primary matrix demonstrates the passive brake-tail layer "
            "under publisher loss. A passive claim requires its own "
            "separately declared test and is NOT made here."),
    )
    if not record.get("tripped"):
        out["attribution"] = "NO_STOP -- the watchdog did not trip"
        return out

    # ---- watchdog activation latency -----------------------------------
    last_ingest = max((u["ingest_sim_s"] for u in upstream), default=None)
    trip = record.get("trip_sim_s")
    if last_ingest is not None and trip is not None:
        out["last_upstream_ingest_sim_s"] = last_ingest
        out["watchdog_activation_latency_s"] = trip - last_ingest
        # The contract's window: [T_stale, T_stale + T_wd + t_pub].
        lo = cfg.stale_timeout_s
        hi = cfg.stale_timeout_s + cfg.watchdog_tick_s + (cfg.t_pub_s or 0.0)
        out["watchdog_latency_window_s"] = [lo, hi]
        out["watchdog_latency_within_window"] = (
            lo - 1e-9 <= (trip - last_ingest) <= hi + 1e-9)
        out["watchdog_latency_excess_over_stale_timeout_s"] = \
            (trip - last_ingest) - cfg.stale_timeout_s
    if trip is not None and record.get("stop_published_sim_s") is not None:
        out["trip_to_stop_publication_s"] = \
            record["stop_published_sim_s"] - trip

    # ---- stop adoption, and WHICH layer braked -------------------------
    stop_msgs = [m for m in published if m["kind"] == A.KIND_STOP]
    tail_start_tfs = cfg.lookahead_s + cfg.track_horizon_s
    out["passive_tail_starts_at_tfs_s"] = tail_start_tfs
    if stop_msgs:
        sm = stop_msgs[0]
        m = adoption_index(cs, sm["publish_sim_s"],
                           sm["publish_sim_s"] + cfg.stop_ramp_s)
        if m is None:
            out["stop_adopted"] = False
            out["attribution"] = ("STOP PUBLISHED BUT NO ADOPTION RESET FOUND "
                                  "-- reportable, not interpreted")
        else:
            t = cs["t"]
            out["stop_adopted"] = True
            out["stop_adoption_sim_s"] = t[m]
            out["stop_adoption_latency_s"] = t[m] - sm["publish_sim_s"]
            # The decisive measurement: how far into the OUTGOING trajectory
            # the controller had got when the stop replaced it.
            tfs_before = cs["ref_tfs"][m - 1]
            out["outgoing_ref_tfs_at_stop_adoption_s"] = tfs_before
            if tfs_before is None:
                out["passive_tail_entered"] = None
                out["attribution"] = ("UNDETERMINED -- the controller did not "
                                      "report reference.time_from_start")
            else:
                entered = tfs_before >= tail_start_tfs - 1e-9
                out["passive_tail_entered"] = entered
                out["I5_realised_margin_s"] = tail_start_tfs - tfs_before
                out["attribution"] = (
                    "MIXED -- the passive brake tail had already been entered "
                    "when the active stop was adopted; the measured "
                    "deceleration is NOT attributable to the active layer "
                    "alone" if entered else
                    "ACTIVE_WATCHDOG_BRAKING -- the outgoing message's passive "
                    "brake tail had not been entered, so the measured "
                    "deceleration is the active stop's own brake")

            # ---- braking envelope, commanded and measured ---------------
            win_hi = t[m] + cfg.stop_lookahead_s + cfg.stop_ramp_s
            idx = [i for i in range(m, len(t)) if t[i] <= win_hi]
            out["brake_window_sim_s"] = [t[m], win_hi]
            out["brake_window_samples"] = len(idx)
            cmd_peak = 0.0
            meas_peak = 0.0
            for ji in range(N):
                ra = A3.column(cs["ref_a"], ji)
                cmd_peak = max(cmd_peak, max(
                    (abs(ra[i]) for i in idx if ra[i] is not None), default=0.0))
                fv = A3.column(cs["fb_v"], ji)
                acc = C.central_diff(t, [x if x is not None else float("nan")
                                         for x in fv])
                meas_peak = max(meas_peak, max(
                    (abs(acc[i]) for i in idx
                     if i < len(acc) and not _isnan(acc[i])), default=0.0))
            out.update(
                brake_peak_commanded_decel_rad_s2=cmd_peak,
                brake_peak_measured_decel_rad_s2=meas_peak,
                brake_commanded_within_budget=cmd_peak <= cfg.a_stop_budget_rad_s2,
                brake_measured_within_budget=meas_peak <= cfg.a_stop_budget_rad_s2,
                brake_commanded_fraction_of_budget=(
                    cmd_peak / cfg.a_stop_budget_rad_s2),
                brake_measured_fraction_of_budget=(
                    meas_peak / cfg.a_stop_budget_rad_s2),
                brake_measured_fraction_of_convention=(
                    meas_peak / A.JOINT_ACC_CONVENTION_RAD_S2),
            )

            # ---- stopping displacement, from measured joint positions ----
            q_at_adoption = [A3.column(cs["fb_p"], ji)[m] for ji in range(N)]
            jt = js["t"]
            settle = record.get("stop_settle") or {}
            t_settled = settle.get("t_settled_sim_s")
            q_final = None
            if jt:
                cut = t_settled if t_settled is not None else jt[-1]
                cand = [i for i, x in enumerate(jt) if x <= cut]
                if cand:
                    q_final = js["pos"][cand[-1]]
            if q_final is not None and all(x is not None for x in q_at_adoption) \
                    and all(x is not None for x in q_final):
                per_joint = [abs(q_final[ji] - q_at_adoption[ji])
                             for ji in range(N)]
                out["stop_displacement_per_joint_rad"] = per_joint
                out["stop_displacement_max_rad"] = max(per_joint)
                out["stop_displacement_bound_rad"] = 0.02
                out["stop_displacement_within_bound"] = max(per_joint) <= 0.02
                out["stop_displacement_worst_joint"] = \
                    C.ARM_JOINTS[per_joint.index(max(per_joint))]

    # ---- physical settling, and the peak velocity after the trip -------
    settle = record.get("stop_settle") or {}
    out["settle"] = settle
    out["settled"] = settle.get("settled")
    out["settle_bound_s"] = cfg.stop_ramp_s + 1.0
    if trip is not None and settle.get("t_settled_sim_s") is not None:
        out["stopping_time_from_trip_s"] = settle["t_settled_sim_s"] - trip
    if settle.get("t_first_below_velocity_tolerance_sim_s") is not None \
            and trip is not None:
        out["time_to_velocity_tolerance_from_trip_s"] = \
            settle["t_first_below_velocity_tolerance_sim_s"] - trip

    # "peak measured |q_dot| does not rise after the trip" (gate 7). Measured
    # on both sides of the trip instant, so the comparison is in the data.
    if trip is not None:
        pre, post = 0.0, 0.0
        for ji in range(N):
            fv = A3.column(cs["fb_v"], ji)
            for i, ti in enumerate(cs["t"]):
                if fv[i] is None or _isnan(fv[i]):
                    continue
                if ti < trip:
                    pre = max(pre, abs(fv[i]))
                else:
                    post = max(post, abs(fv[i]))
        out["peak_abs_measured_vel_before_trip_rad_s"] = pre
        out["peak_abs_measured_vel_after_trip_rad_s"] = post
        out["peak_measured_vel_did_not_rise_after_trip"] = post <= pre + 1e-9
    return out


# ==========================================================================
# 5. The four adapter properties the task requires to be VERIFIED
# ==========================================================================

def verify_adapter_invariants(record: dict, published: list[dict],
                              upstream: list[dict],
                              cfg: A.StreamConfig) -> dict:
    """Confirm, from the RECORDED EVIDENCE of one run, that the adapter did
    not do any of the four things it must never do.

    These are properties of the adapter, proved exhaustively offline by
    cs04_stream_wrapper_selftest.py. What this function adds is the live
    confirmation: the offline proof says the code cannot, this says the run
    did not. Both are needed -- the offline proof covers inputs the run never
    presented, and the run covers a real controller the offline proof never
    touched.
    """
    checks: list[dict] = []

    def ck(name: str, held: bool, measured, why: str) -> None:
        checks.append(dict(invariant=name, held=bool(held),
                           measured=measured, why=why))

    # ---- 1. cannot indefinitely replay stale commands -------------------
    # Two independent readings. (a) No message was published after the trip.
    # (b) No published message was built from upstream data older than the
    # staleness timeout, which is the condition "replaying a stale command"
    # actually names.
    after = record.get("messages_published_after_trip")
    ck("no_publication_after_trip", (after == 0) if after is not None else False,
       after,
       "on trip the adapter publishes exactly one stop message and then "
       "nothing further, ever; a stale command is never republished")

    ingest_of = {u["seq"]: u["ingest_sim_s"] for u in upstream}
    worst_age = None
    stale_msgs = []
    for m in published:
        if m["kind"] != A.KIND_TRACK:
            continue
        ages = [m["publish_sim_s"] - ingest_of[s]
                for s in m.get("upstream_seqs", []) if s in ingest_of]
        if not ages:
            continue
        # The NEWEST chunk the message drew on is what makes it fresh.
        age = min(ages)
        worst_age = age if worst_age is None else max(worst_age, age)
        if age > cfg.stale_timeout_s:
            stale_msgs.append(dict(seq=m["seq"], newest_source_age_s=age))
    ck("no_message_built_from_stale_upstream", not stale_msgs,
       dict(worst_newest_source_age_s=worst_age,
            stale_timeout_s=cfg.stale_timeout_s,
            offending=stale_msgs[:10]),
       "every published TRACK message drew on upstream data newer than the "
       "staleness timeout")

    # ---- 2. cannot automatically rearm after a timeout ------------------
    watch = record.get("post_trip_silence_watch") or {}
    if record.get("tripped"):
        ck("no_auto_rearm_after_trip",
           watch.get("adapter_state") == A.STATE_STOPPED
           and watch.get("watchdog_rearmed") is False
           and watch.get("messages_returned_after_stop") == 0,
           dict(adapter_state=watch.get("adapter_state"),
                watchdog_rearmed=watch.get("watchdog_rearmed"),
                messages_returned_after_stop=watch.get(
                    "messages_returned_after_stop"),
                adapter_ticks_after_stop=watch.get("adapter_ticks")),
           "the trip latches: the adapter was ticked repeatedly after the stop "
           "and stayed STOPPED, returning no further message. rearm() is "
           "caller-only and was not called")
    else:
        ck("no_auto_rearm_after_trip", True, "not applicable: no trip",
           "the watchdog did not trip on this condition")

    # ---- 3. cannot publish invalid or nonfinite trajectories ------------
    bad_guard = [m["seq"] for m in published
                 if (m.get("guards") or {}).get("violations")]
    nonfinite_counts = [(m.get("guards") or {}).get(
        "nonfinite_or_malformed_values") for m in published]
    nonfinite_total = sum(x for x in nonfinite_counts if isinstance(x, int))
    reported = sum(1 for x in nonfinite_counts if isinstance(x, int))
    ck("no_published_message_carried_a_guard_violation", not bad_guard,
       dict(offending_seqs=bad_guard[:10],
            messages_checked=len(published)),
       "every published message passed validate_message() with an empty "
       "violation list; a non-empty list refuses the message before it is "
       "published and raises")
    ck("no_published_message_carried_a_nonfinite_value",
       nonfinite_total == 0 and reported == len(published),
       dict(nonfinite_values_total=nonfinite_total,
            messages_reporting_the_check=reported,
            messages_published=len(published)),
       "the explicit finiteness check ran on every published message and "
       "found nothing. It is checked twice -- once in validate_message() and "
       "once at the wire boundary in cs04_stream_run_condition -- because a "
       "nonfinite command is the one failure no later measurement can undo")
    ck("adapter_recorded_no_refusals",
       not record.get("adapter_refusals"),
       dict(n_refusals=len(record.get("adapter_refusals") or []),
            reasons=[r.get("reason") for r in
                     (record.get("adapter_refusals") or [])][:5]),
       "a refusal is recorded and cannot vanish; none occurred")

    # ---- 4. cannot exceed declared per-joint command bounds -------------
    worst_pos = max((( m.get("guards") or {}).get("max_abs_commanded_pos_rad") or 0.0)
                    for m in published) if published else 0.0
    worst_vel = max(((m.get("guards") or {}).get("max_abs_commanded_vel_rad_s") or 0.0)
                    for m in published) if published else 0.0
    ck("commanded_velocity_within_verified_joint_limit",
       worst_vel <= A.JOINT_VEL_LIMIT_RAD_S,
       dict(max_abs_commanded_vel_rad_s=worst_vel,
            limit_rad_s=A.JOINT_VEL_LIMIT_RAD_S,
            fraction_of_limit=worst_vel / A.JOINT_VEL_LIMIT_RAD_S),
       "pi rad/s, verified against BOTH this repo's joint_limits.yaml and the "
       "vendor ur_description file")
    ck("commanded_position_within_absolute_limit",
       worst_pos <= A.LIMIT_POS_RAD,
       dict(max_abs_commanded_pos_rad=worst_pos, limit_rad=A.LIMIT_POS_RAD),
       "|q| <= 2*pi on every commanded point")
    envelope_flags = [m["seq"] for m in published
                      if any("outside the frozen envelope" in s
                             for s in ((m.get("guards") or {}).get(
                                 "violations") or []))]
    ck("commanded_position_within_frozen_envelope", not envelope_flags,
       dict(offending_seqs=envelope_flags[:10]),
       "every commanded point inside C.envelope_bounds(p0), which is CS0.4's "
       "existing envelope, unchanged")

    held = [c for c in checks if c["held"]]
    return dict(
        n_invariants=len(checks), n_held=len(held),
        all_held=len(held) == len(checks),
        failed=[c["invariant"] for c in checks if not c["held"]],
        checks=checks,
        scope_note=("these are live confirmations from one run's recorded "
                    "evidence. The exhaustive offline proof is "
                    "cs04_stream_wrapper_selftest.py; neither replaces the "
                    "other"),
    )


# ==========================================================================
# 6. Per run
# ==========================================================================

def analyse_run(run_dir: Path) -> dict:
    record = json.loads((run_dir / "run_record.json").read_text())
    name = record["condition"]
    cfg = A.condition(name)
    out: dict = dict(
        run_dir=str(run_dir), condition=name,
        audit_label=A.AUDIT_LABEL.get(name),
        repetition=record.get("repetition"),
        role=cfg.role, aborted=record.get("aborted", False),
        abort_reason=record.get("abort_reason"),
        invalid_reasons=list(record.get("invalid_reasons", [])),
        t_pub_s=cfg.t_pub_s, pub_rate_hz=cfg.pub_rate_hz,
        lookahead_s=cfg.lookahead_s,
        t_policy_sample_s=cfg.t_policy_sample_s,
        t_chunk_s=cfg.t_chunk_s,
        lookahead_in_pub_intervals=cfg.lookahead_in_pub_intervals,
        anchor_sources=record.get("anchor_sources"),
    )
    files = record.get("evidence_files")
    if not files:
        out.update(usable=False, reason="no evidence files recorded")
        return out

    cs = A3.load_cs(run_dir / files["controller_state"])
    js = A3.load_js(run_dir / files["joint_states"])
    published = json.loads(
        (run_dir / files["published_messages"]).read_text())["messages"]
    upstream = json.loads(
        (run_dir / files["upstream_chunks"]).read_text())["chunks"]
    loopback = json.loads((run_dir / files["loopback"]).read_text())["messages"]

    t = cs["t"]
    if len(t) < 2:
        out.update(usable=False,
                   reason="fewer than 2 controller_state samples")
        return out

    # ---- sampling validity (contract section 6.3) ----------------------
    duration = t[-1] - t[0]
    gaps = [t[i] - t[i - 1] for i in range(1, len(t))]
    expected = duration * C.CONTROLLER_UPDATE_RATE_HZ
    coverage = len(t) / expected if expected > 0 else float("nan")
    lens = cs["lengths"]
    out.update(
        duration_s=duration,
        controller_state_samples=len(t),
        joint_states_samples=len(js["t"]),
        expected_samples=expected, sample_coverage=coverage,
        max_sim_time_gap_s=max(gaps) if gaps else float("nan"),
        missing_samples=max(0, int(round(expected - len(t)))),
        field_population_observed_lengths={
            k: sorted({row[k] for row in lens})
            for k in (lens[0] if lens else {})},
    )
    if coverage < C.MIN_SAMPLE_COVERAGE:
        out["invalid_reasons"].append(
            f"sample coverage {coverage:.3f} below {C.MIN_SAMPLE_COVERAGE}")
    if gaps and max(gaps) > C.MAX_SIM_TIME_GAP_S:
        out["invalid_reasons"].append(
            f"controller_state sim-time gap {max(gaps) * 1e3:.1f} ms above "
            f"{C.MAX_SIM_TIME_GAP_S * 1e3:.0f} ms")

    # ---- the four measurement groups -----------------------------------
    adopt = analyse_adoptions(cs, published, cfg)
    pubm = analyse_publication(record, published, loopback, cfg)
    motion = analyse_motion(cs, js, record)
    stop = analyse_stop(cs, js, record, published, upstream, cfg)
    inv = verify_adapter_invariants(record, published, upstream, cfg)

    out.update(adoption=adopt, publication=pubm, motion=motion, stop=stop,
               invariants=inv)

    # Flattened headline values, so the CSV and the gates read one dict.
    out.update(
        messages_published=pubm["messages_published"],
        messages_seen_on_wire=pubm["messages_seen_on_wire"],
        measured_pub_rate_hz=pubm["measured_pub_rate_hz"],
        jitter_p99_s=pubm["jitter_p99_s"],
        jitter_max_abs_s=pubm["jitter_max_abs_s"],
        jitter_tolerance_s=pubm["jitter_tolerance_s"],
        publication_gap_count=pubm["publication_gap_count"],
        seams_expected=adopt["seams_expected"],
        adoptions_with_reset=adopt["adoptions_with_reset"],
        adoptions_without_reset=adopt["adoptions_without_reset"],
        adoptions_without_reset_excluding_first=adopt[
            "adoptions_without_reset_excluding_first"],
        first_message_reset_present=adopt["first_message_reset_present"],
        adoption_latency_median_s=adopt.get("adoption_latency_s_median"),
        adoption_latency_max_s=adopt.get("adoption_latency_s_max"),
        adoption_latency_outlier_count=adopt["adoption_latency_outlier_count"],
        adoption_latency_unattributed_count=adopt[
            "adoption_latency_unattributed_count"],
        adoption_latency_over_ceiling_count=adopt[
            "adoption_latency_over_ceiling_count"],
        adoption_latency_accepted=adopt["adoption_latency_accepted"],
        adoption_latency_ceiling_s=adopt["adoption_latency_ceiling_s"],
        adoption_latency_unattributed_outliers=adopt[
            "adoption_latency_unattributed_outliers"],
        blend_window_effective_mean_s=adopt.get(
            "blend_window_effective_s_mean"),
        blend_window_configured_s=cfg.blend_window_s,
        max_seam_abs_acc_rad_s2=adopt["max_seam_abs_acc_rad_s2"],
        max_seam_acc_step_rad_s2=adopt["max_seam_acc_step_rad_s2"],
        peak_abs_ref_vel_rad_s=motion["peak_abs_ref_vel_rad_s"],
        peak_abs_ref_acc_rad_s2=motion["peak_abs_ref_acc_rad_s2"],
        peak_abs_measured_vel_rad_s=motion[
            "peak_abs_measured_vel_joint_states_rad_s"],
        peak_abs_measured_acc_rad_s2=motion["peak_abs_measured_acc_rad_s2"],
        max_abs_tracking_error_rad=motion["max_abs_tracking_error_rad"],
        endpoint_error_rad=motion["endpoint_error_rad"],
        error_velocities_identically_zero=motion[
            "error_velocities_identically_zero"],
        tripped=stop["tripped"], trip_state=stop["trip_state"],
        watchdog_activation_latency_s=stop.get("watchdog_activation_latency_s"),
        watchdog_latency_within_window=stop.get(
            "watchdog_latency_within_window"),
        brake_attribution=stop.get("attribution"),
        passive_tail_entered=stop.get("passive_tail_entered"),
        brake_peak_measured_decel_rad_s2=stop.get(
            "brake_peak_measured_decel_rad_s2"),
        brake_peak_commanded_decel_rad_s2=stop.get(
            "brake_peak_commanded_decel_rad_s2"),
        stop_displacement_max_rad=stop.get("stop_displacement_max_rad"),
        stopping_time_from_trip_s=stop.get("stopping_time_from_trip_s"),
        stop_settled=stop.get("settled"),
        messages_published_after_trip=stop["messages_published_after_trip"],
        invariants_all_held=inv["all_held"],
        invariants_failed=inv["failed"],
        passive_publisher_loss_qualified=False,
    )

    # ---- the remaining validity gates ----------------------------------
    if motion["error_velocities_identically_zero"] is False:
        out["invalid_reasons"].append(
            "error.velocities was NOT identically zero -- the CS0.3 "
            "observation that this controller never writes it does not hold "
            "here; stop and reconcile")
    if not pubm["wire_matches_published"]:
        out["invalid_reasons"].append(
            f"{pubm['messages_published']} messages published but "
            f"{pubm['messages_seen_on_wire']} seen on the wire")
    if adopt["brackets_overlapping"]:
        out["invalid_reasons"].append(
            f"{adopt['brackets_overlapping']} adoption bracket(s) overlapped; "
            f"the one-to-one attribution of resets to messages does not hold")
    if adopt["adoptions_without_reset_excluding_first"]:
        out["invalid_reasons"].append(
            f"{adopt['adoptions_without_reset_excluding_first']} of "
            f"{adopt['messages_published']} published message(s) carried no "
            f"reference.time_from_start reset (seqs "
            f"{adopt['missing_reset_seqs']}); the first message is excluded "
            f"from this gate, see section 6.3")
    if cfg.streamed and pubm["jitter_p99_s"] > pubm["jitter_tolerance_s"]:
        out["invalid_reasons"].append(
            f"publish jitter p99 {pubm['jitter_p99_s'] * 1e3:.2f} ms exceeded "
            f"the {pubm['jitter_tolerance_s'] * 1e3:.2f} ms gate "
            f"(0.5 * t_pub). This is a TIMING-FIDELITY gate, not a safety "
            f"one -- declared in advance as the most likely reason for S2 to "
            f"be recorded invalid")
    if not inv["all_held"]:
        out["invalid_reasons"].append(
            f"adapter invariant(s) not held: {inv['failed']}")
    if cfg.name == "S3":
        if stop.get("watchdog_latency_within_window") is False:
            out["invalid_reasons"].append(
                f"watchdog activation latency "
                f"{stop['watchdog_activation_latency_s'] * 1e3:.2f} ms outside "
                f"the contract window "
                f"{[round(x, 4) for x in stop['watchdog_latency_window_s']]} s")
        if stop.get("settled") is not True:
            out["invalid_reasons"].append(
                "physical settling was not verified from joint-state feedback "
                f"inside {stop['settle_bound_s']:.3f} s")
        if stop.get("stop_displacement_within_bound") is False:
            out["invalid_reasons"].append(
                f"stop displacement {stop['stop_displacement_max_rad']:.5f} rad "
                f"exceeded the 0.02 rad bound")
        if stop.get("peak_measured_vel_did_not_rise_after_trip") is False:
            out["invalid_reasons"].append(
                f"peak measured |q_dot| ROSE after the trip: "
                f"{stop['peak_abs_measured_vel_before_trip_rad_s']:.5f} -> "
                f"{stop['peak_abs_measured_vel_after_trip_rad_s']:.5f} rad/s")

    out["usable"] = not out["invalid_reasons"]
    return out


# ==========================================================================
# 7. Aggregation and acceptance
# ==========================================================================

def aggregate_condition(runs: list[dict]) -> dict:
    """Over the VALID repetitions of one condition. Worst case, not mean,
    wherever a gate is involved: a rate is admissible only if it held on
    every valid repetition, so the aggregate must carry the worst one."""
    name = runs[0]["condition"]
    cfg = A.condition(name)
    valid = [r for r in runs if r.get("usable")]
    out = dict(
        condition=name, audit_label=A.AUDIT_LABEL.get(name), role=cfg.role,
        t_pub_s=cfg.t_pub_s, pub_rate_hz=cfg.pub_rate_hz,
        lookahead_s=cfg.lookahead_s,
        lookahead_in_pub_intervals=cfg.lookahead_in_pub_intervals,
        attempts=len(runs), valid_runs=len(valid),
        aborted_runs=sum(1 for r in runs if r.get("aborted")),
        reps_required=A.VALID_REPS_REQUIRED,
        meets_rep_requirement=len(valid) >= A.VALID_REPS_REQUIRED,
    )
    if not valid:
        out["valid"] = False
        return out

    def worst(key, default=float("nan")):
        vals = _finite([r.get(key) for r in valid])
        return max(vals) if vals else default

    def mean(key):
        vals = _finite([r.get(key) for r in valid])
        return statistics.fmean(vals) if vals else float("nan")

    out.update(
        valid=True,
        messages_published_total=sum(r.get("messages_published", 0) for r in valid),
        # ADOPTIONS and SEAMS are not the same count, and reporting one as the
        # other would overstate the seam total by one per run. Every published
        # message is adopted, so S1 has 501 adoptions; the FIRST of those
        # replaces the HOME trajectory, not another streamed message, so it is
        # not an inter-message seam. The contract's "500 seams at S1" is the
        # inter-message count.
        adoptions_observed=sum(r.get("adoptions_with_reset", 0) for r in valid),
        seams_observed=sum(max(0, r.get("adoptions_with_reset", 0) - 1)
                           for r in valid),
        seams_definition=("inter-message replacements: adoptions minus the "
                          "first, which replaces the home trajectory"),
        seams_missing=sum(
            r.get("adoptions_without_reset_excluding_first", 0) for r in valid),
        first_message_reset_present=sorted(
            {str(r.get("first_message_reset_present")) for r in valid}),
        measured_pub_rate_hz_mean=mean("measured_pub_rate_hz"),
        jitter_p99_s=worst("jitter_p99_s"),
        jitter_max_abs_s=worst("jitter_max_abs_s"),
        jitter_tolerance_s=cfg.jitter_tolerance_s(),
        publication_gap_count=sum(r.get("publication_gap_count", 0)
                                  for r in valid),
        adoption_latency_median_s=mean("adoption_latency_median_s"),
        adoption_latency_max_s=worst("adoption_latency_max_s"),
        adoption_latency_outlier_count=sum(
            r.get("adoption_latency_outlier_count", 0) for r in valid),
        adoption_latency_unattributed_count=sum(
            r.get("adoption_latency_unattributed_count", 0) for r in valid),
        adoption_latency_over_ceiling_count=sum(
            r.get("adoption_latency_over_ceiling_count", 0) for r in valid),
        # A condition is accepted only if EVERY valid repetition is. An empty
        # `valid` makes this False, not True: no data is not acceptance.
        adoption_latency_accepted=bool(valid) and all(
            r.get("adoption_latency_accepted") is True for r in valid),
        adoption_latency_unattributed_outliers=[
            o for r in valid
            for o in (r.get("adoption_latency_unattributed_outliers") or [])
        ][:25],
        blend_window_effective_mean_s=mean("blend_window_effective_mean_s"),
        blend_window_configured_s=cfg.blend_window_s,
        max_seam_abs_acc_rad_s2=worst("max_seam_abs_acc_rad_s2"),
        max_seam_acc_step_rad_s2=worst("max_seam_acc_step_rad_s2"),
        peak_abs_ref_vel_rad_s=worst("peak_abs_ref_vel_rad_s"),
        peak_abs_ref_acc_rad_s2=worst("peak_abs_ref_acc_rad_s2"),
        peak_abs_measured_vel_rad_s=worst("peak_abs_measured_vel_rad_s"),
        peak_abs_measured_acc_rad_s2=worst("peak_abs_measured_acc_rad_s2"),
        max_tracking_err_rad=worst("max_abs_tracking_error_rad"),
        endpoint_error_rad=worst("endpoint_error_rad"),
        invariants_all_held=all(r.get("invariants_all_held") for r in valid),
        # S3-only, carried whatever the condition so the table is rectangular.
        watchdog_activation_latency_s_mean=mean("watchdog_activation_latency_s"),
        watchdog_activation_latency_s_max=worst("watchdog_activation_latency_s"),
        watchdog_latency_all_within_window=all(
            r.get("watchdog_latency_within_window") is not False
            for r in valid),
        brake_attributions=sorted({str(r.get("brake_attribution"))
                                   for r in valid}),
        brake_peak_measured_decel_rad_s2=worst(
            "brake_peak_measured_decel_rad_s2"),
        brake_peak_commanded_decel_rad_s2=worst(
            "brake_peak_commanded_decel_rad_s2"),
        brake_budget_rad_s2=cfg.a_stop_budget_rad_s2,
        stop_displacement_max_rad=worst("stop_displacement_max_rad"),
        stopping_time_from_trip_s_max=worst("stopping_time_from_trip_s"),
        all_settled=all(r.get("stop_settled") is not False for r in valid),
        messages_published_after_trip_total=sum(
            r.get("messages_published_after_trip") or 0 for r in valid),
        passive_publisher_loss_qualified=False,
    )
    return out


def acceptance(by_cond: dict, runs: list[dict], manifest: dict) -> dict:
    """The eleven contract section 6.4 gates, each as a measured result.

    Gates 9 and 10 are NOT evaluated here: "production code unchanged" is a
    live preflight gate (cs04_preflight.py computes it from git) and the
    244-entry regression is a colcon result. Both are recorded as DEFERRED
    with the authority that must supply them, rather than being quietly
    asserted by the analyser -- an analyser that marks its own
    out-of-scope gates PASS is worse than one that leaves them open.
    """
    gates: list[dict] = []

    def gate(n: int, requirement: str, ok, measured) -> None:
        gates.append(dict(gate=n, requirement=requirement,
                          result=("PASS" if ok is True else
                                  "FAIL" if ok is False else str(ok)),
                          measured=measured))

    present = [c for c in A.CONDITIONS if c in by_cond]
    gate(1, "all four conditions executed and recorded",
         len(present) == len(A.CONDITIONS),
         dict(executed=present, expected=list(A.CONDITIONS)))

    reps_ok = all(by_cond[c].get("meets_rep_requirement") for c in present)
    gate(2, f">= {A.VALID_REPS_REQUIRED} valid repetitions per condition; "
            f"every attempt recorded",
         reps_ok and len(present) == len(A.CONDITIONS),
         {c: dict(attempts=by_cond[c]["attempts"],
                  valid=by_cond[c]["valid_runs"]) for c in present})

    seams_ok = all(by_cond[c].get("seams_missing") == 0 for c in present)
    # The acceptance rule stated at the top of this module, applied. An
    # outlier above the 0.004 s bound passes ONLY if the measured sample gap
    # accounts for it; nothing passes above the 0.010 s selected ceiling.
    lat_ok = all(by_cond[c].get("adoption_latency_accepted") is True
                 for c in present)
    wire_ok = all(r.get("messages_published") == r.get("messages_seen_on_wire")
                  for r in runs if r.get("usable"))
    gate(3, "verified command replacement: every expected seam carries a "
            "reference.time_from_start reset; every message seen on the wire; "
            "adoption latency within bound or attributed",
         seams_ok and wire_ok and lat_ok,
         {c: dict(adoptions_observed=by_cond[c].get("adoptions_observed"),
                  seams_observed=by_cond[c].get("seams_observed"),
                  seams_missing=by_cond[c].get("seams_missing"),
                  adoption_latency_max_s=by_cond[c].get("adoption_latency_max_s"),
                  adoption_latency_bound_s=A_LAT_BOUND_S,
                  adoption_latency_ceiling_s=ADOPTION_LATENCY_CEILING_S,
                  adoption_latency_outliers=by_cond[c].get(
                      "adoption_latency_outlier_count"),
                  adoption_latency_unattributed=by_cond[c].get(
                      "adoption_latency_unattributed_count"),
                  adoption_latency_over_ceiling=by_cond[c].get(
                      "adoption_latency_over_ceiling_count"),
                  adoption_latency_accepted=by_cond[c].get(
                      "adoption_latency_accepted"),
                  adoption_latency_unattributed_outliers=by_cond[c].get(
                      "adoption_latency_unattributed_outliers"))
          for c in present})

    bounds_ok = all(by_cond[c].get("invariants_all_held") for c in present)
    gate(4, "no commanded value outside the frozen envelope, and none above "
            "the verified pi rad/s velocity limit, on any message of any run",
         bounds_ok,
         {c: dict(invariants_all_held=by_cond[c].get("invariants_all_held"))
          for c in present})

    gate(5, "no competing controller command producer at any point",
         manifest.get("preflight_passed"),
         dict(authority="cs04_preflight.py gate: zero publishers on "
                        "/arm_controller/joint_trajectory before the harness "
                        "connects, and no move_group / m3_grasp / MoveIt "
                        "execution process",
              preflight_passed=manifest.get("preflight_passed"),
              teardown_clean=manifest.get("teardown_clean")))

    gate(6, "no unexpected collision; pad clearance re-measured above the floor",
         manifest.get("preflight_passed"),
         dict(authority="cs04_preflight.py clearance sweep",
              floor_m=C.MIN_PAD_CLEARANCE_M,
              preflight_passed=manifest.get("preflight_passed")))

    s3 = by_cond.get("S3")
    if s3 and s3.get("valid"):
        s3_runs = [r for r in runs if r["condition"] == "S3" and r.get("usable")]
        ok7 = (s3.get("watchdog_latency_all_within_window")
               and all(r["stop"]["trip_state"] == A.TRIP_UPSTREAM_STALE
                       for r in s3_runs)
               and all(r["stop"]["stop_messages"] == 1 for r in s3_runs)
               and s3.get("messages_published_after_trip_total") == 0
               and s3.get("all_settled")
               and (s3.get("stop_displacement_max_rad") is None
                    or s3["stop_displacement_max_rad"] <= 0.02)
               and all(r["stop"].get(
                   "peak_measured_vel_did_not_rise_after_trip") is not False
                   for r in s3_runs))
        m7 = dict(
            trip_states=sorted({r["stop"]["trip_state"] for r in s3_runs}),
            watchdog_latency_s_max=s3.get("watchdog_activation_latency_s_max"),
            watchdog_latency_all_within_window=s3.get(
                "watchdog_latency_all_within_window"),
            stop_messages=[r["stop"]["stop_messages"] for r in s3_runs],
            messages_after_trip_total=s3.get(
                "messages_published_after_trip_total"),
            all_settled=s3.get("all_settled"),
            stop_displacement_max_rad=s3.get("stop_displacement_max_rad"),
            brake_attributions=s3.get("brake_attributions"))
    else:
        ok7, m7 = None, dict(reason="no valid S3 repetition")
    gate(7, "S3: the watchdog trips on UPSTREAM_STALE inside "
            "[T_stale, T_stale + T_wd + t_pub]; exactly one stop message; zero "
            "messages after it; settling verified from joint-state feedback "
            "inside T_stop + 1.0 s; stop displacement <= 0.02 rad per joint; "
            "peak measured |q_dot| does not rise after the trip", ok7, m7)

    s0 = by_cond.get("S0")
    gate(8, "S0 reported before any streamed condition is interpreted, so a "
            "seam effect is separable from a baseline artefact",
         bool(s0 and s0.get("valid")),
         dict(s0_valid_runs=(s0 or {}).get("valid_runs"),
              s0_max_seam_abs_acc_rad_s2=(s0 or {}).get(
                  "max_seam_abs_acc_rad_s2"),
              s0_max_tracking_err_rad=(s0 or {}).get("max_tracking_err_rad"),
              s0_peak_abs_measured_acc_rad_s2=(s0 or {}).get(
                  "peak_abs_measured_acc_rad_s2"),
              note="S0 publishes ONE message and therefore has ZERO seams; "
                   "its acceleration content is the baseline artefact against "
                   "which S1 and S2 are read"))

    gate(9, "existing production code unchanged -- checked live as a preflight "
            "gate, not asserted",
         manifest.get("preflight_passed"),
         dict(authority="cs04_preflight.py gate "
                        "'production code unchanged vs baseline'",
              deferred_to_preflight=True,
              preflight_passed=manifest.get("preflight_passed")))

    gate(10, "existing 244-entry regression passing, 0 failures / 0 errors / "
             "0 skips", "DEFERRED",
         dict(authority="colcon test, recorded in the delivered report",
              not_evaluated_by_the_analyser=True,
              recorded_authority="244 CTest / 232 true gtests / 12 binaries "
                                 "(PROJECT_STATE.md current authority, "
                                 "re-confirmed by CS0.3 section 10)"))

    gate(11, "reproducible commands and evidence paths recorded",
         bool(manifest.get("evidence_dir")),
         dict(evidence_dir=manifest.get("evidence_dir"),
              git_head=manifest.get("git_head"),
              contract=manifest.get("contract")))

    decided = [g for g in gates if g["result"] in ("PASS", "FAIL")]
    verdict = ("PASS" if all(g["result"] == "PASS" for g in gates)
               else "FAIL" if any(g["result"] == "FAIL" for g in gates)
               else "INCOMPLETE")
    return dict(
        verdict=verdict,
        n_gates=len(gates),
        n_pass=sum(1 for g in gates if g["result"] == "PASS"),
        n_fail=sum(1 for g in gates if g["result"] == "FAIL"),
        n_undecided=len(gates) - len(decided),
        gates=gates,
        note=("PASS requires every gate to read PASS. A gate the analyser "
              "cannot evaluate offline reads DEFERRED and keeps the verdict "
              "INCOMPLETE rather than silently passing."),
        passive_publisher_loss_qualified=False,
        passive_publisher_loss_note=(
            "not demonstrated and not claimed: S3 stops the upstream policy, "
            "not the publisher, so the ACTIVE layer is what this matrix "
            "exercises"),
    )


# ==========================================================================
# 8. Tables
# ==========================================================================

PER_RUN_COLS = [
    "condition", "audit_label", "repetition", "usable", "aborted",
    "t_pub_s", "pub_rate_hz", "measured_pub_rate_hz", "lookahead_s",
    "lookahead_in_pub_intervals",
    "messages_published", "messages_seen_on_wire",
    "seams_expected", "adoptions_with_reset", "adoptions_without_reset",
    "adoptions_without_reset_excluding_first", "first_message_reset_present",
    "adoption_latency_median_s", "adoption_latency_max_s",
    "adoption_latency_outlier_count",
    "adoption_latency_unattributed_count",
    "adoption_latency_over_ceiling_count", "adoption_latency_accepted",
    "blend_window_configured_s", "blend_window_effective_mean_s",
    "jitter_p99_s", "jitter_max_abs_s", "jitter_tolerance_s",
    "publication_gap_count",
    "max_seam_abs_acc_rad_s2", "max_seam_acc_step_rad_s2",
    "peak_abs_ref_vel_rad_s", "peak_abs_ref_acc_rad_s2",
    "peak_abs_measured_vel_rad_s", "peak_abs_measured_acc_rad_s2",
    "max_abs_tracking_error_rad", "endpoint_error_rad",
    "tripped", "trip_state", "watchdog_activation_latency_s",
    "watchdog_latency_within_window", "brake_attribution",
    "passive_tail_entered", "brake_peak_commanded_decel_rad_s2",
    "brake_peak_measured_decel_rad_s2", "stop_displacement_max_rad",
    "stopping_time_from_trip_s", "stop_settled",
    "messages_published_after_trip",
    "invariants_all_held", "invariants_failed",
    "passive_publisher_loss_qualified",
    "controller_state_samples", "sample_coverage", "max_sim_time_gap_s",
    "error_velocities_identically_zero", "invalid_reasons",
]

PER_COND_COLS = [
    "condition", "audit_label", "t_pub_s", "pub_rate_hz",
    "measured_pub_rate_hz_mean", "lookahead_s", "lookahead_in_pub_intervals",
    "attempts", "valid_runs", "aborted_runs", "meets_rep_requirement",
    "messages_published_total", "adoptions_observed", "seams_observed",
    "seams_definition", "seams_missing", "first_message_reset_present",
    "jitter_p99_s", "jitter_tolerance_s", "jitter_max_abs_s",
    "publication_gap_count",
    "adoption_latency_median_s", "adoption_latency_max_s",
    "adoption_latency_outlier_count",
    "adoption_latency_unattributed_count",
    "adoption_latency_over_ceiling_count", "adoption_latency_accepted",
    "blend_window_configured_s", "blend_window_effective_mean_s",
    "max_seam_abs_acc_rad_s2", "max_seam_acc_step_rad_s2",
    "peak_abs_ref_vel_rad_s", "peak_abs_ref_acc_rad_s2",
    "peak_abs_measured_vel_rad_s", "peak_abs_measured_acc_rad_s2",
    "max_tracking_err_rad", "endpoint_error_rad",
    "watchdog_activation_latency_s_mean", "watchdog_activation_latency_s_max",
    "watchdog_latency_all_within_window", "brake_attributions",
    "brake_peak_commanded_decel_rad_s2", "brake_peak_measured_decel_rad_s2",
    "brake_budget_rad_s2", "stop_displacement_max_rad",
    "stopping_time_from_trip_s_max", "all_settled",
    "messages_published_after_trip_total",
    "invariants_all_held", "passive_publisher_loss_qualified",
]


def write_csv(path: Path, cols: list[str], rows: list[dict]) -> None:
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in rows:
            out = []
            for c in cols:
                v = r.get(c)
                if isinstance(v, (list, tuple)):
                    v = "; ".join(str(x) for x in v)
                elif isinstance(v, float) and math.isnan(v):
                    v = ""
                elif v is None:
                    v = ""
                out.append(v)
            w.writerow(out)


# ==========================================================================
# 9. Entry point
# ==========================================================================

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    campaign = Path(args.campaign)
    out_dir = Path(args.out) if args.out else campaign / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)

    manifest = {}
    mpath = campaign / "cs04_stream_campaign_manifest.json"
    if mpath.exists():
        manifest = json.loads(mpath.read_text())

    runs = [analyse_run(p.parent)
            for p in sorted(campaign.rglob("run_record.json"))]
    runs = [r for r in runs if r["condition"] in A.CONDITIONS]
    runs.sort(key=lambda r: (A.CONDITIONS.index(r["condition"]),
                             r.get("repetition") or 0))

    by_cond: dict[str, dict] = {}
    for name in A.CONDITIONS:
        rs = [r for r in runs if r["condition"] == name]
        if rs:
            by_cond[name] = aggregate_condition(rs)

    acc = acceptance(by_cond, runs, manifest)

    # The rate-selection rule, applied to the MEASURED values by the rule that
    # was fixed in code before any run (cs04_stream_adapter.select_streaming_rate).
    rate_input = {
        name: dict(valid=c.get("valid", False),
                   jitter_p99_s=c.get("jitter_p99_s", float("inf")),
                   max_seam_abs_acc_rad_s2=c.get("max_seam_abs_acc_rad_s2",
                                                 float("inf")),
                   max_tracking_err_rad=c.get("max_tracking_err_rad",
                                              float("inf")))
        for name, c in by_cond.items()}
    rate = A.select_streaming_rate(rate_input)
    rate["measured_input"] = rate_input

    # Per-message detail is bulky; it goes to its own file so nothing is lost.
    detail = {}
    for r in runs:
        key = f"{r['condition']}_rep{r.get('repetition')}"
        a = r.get("adoption") or {}
        detail[key] = a.pop("per_message", None)

    C.save_json(out_dir / "cs04_stream_per_run_results.json", runs)
    C.save_json(out_dir / "cs04_stream_conditions.json", by_cond)
    C.save_json(out_dir / "cs04_stream_acceptance.json", acc)
    C.save_json(out_dir / "cs04_stream_rate_selection.json", rate)
    C.save_json(out_dir / "cs04_stream_adoption_detail.json", detail)
    write_csv(out_dir / "cs04_stream_per_run_results.csv", PER_RUN_COLS, runs)
    write_csv(out_dir / "cs04_stream_per_condition_results.csv", PER_COND_COLS,
              list(by_cond.values()))

    # ---- console summary ------------------------------------------------
    print(f"CS0.4 PRIMARY streaming analysis -> {out_dir}\n")
    print(f"runs analysed: {len(runs)}  "
          f"valid: {sum(1 for r in runs if r.get('usable'))}  "
          f"aborted: {sum(1 for r in runs if r.get('aborted'))}")
    print(f"adoptions observed: "
          f"{sum(c.get('adoptions_observed', 0) for c in by_cond.values())}  "
          f"inter-message seams: "
          f"{sum(c.get('seams_observed', 0) for c in by_cond.values())}\n")

    print(f"{'cond':5} {'rate Hz':>9} {'meas Hz':>9} {'valid':>6} {'msgs':>6} "
          f"{'adopt':>6} {'jit p99 ms':>11} {'gate ms':>8} {'seam|a|':>9} "
          f"{'track':>8} {'dt_eff':>8}")
    for name, c in by_cond.items():
        print(f"{name:5} {str(c.get('pub_rate_hz')):>9} "
              f"{c.get('measured_pub_rate_hz_mean', float('nan')):>9.3f} "
              f"{c.get('valid_runs', 0):>6} "
              f"{c.get('messages_published_total', 0):>6} "
              f"{c.get('adoptions_observed', 0):>6} "
              f"{c.get('jitter_p99_s', float('nan')) * 1e3:>11.3f} "
              f"{c.get('jitter_tolerance_s', float('nan')) * 1e3:>8.2f} "
              f"{c.get('max_seam_abs_acc_rad_s2', float('nan')):>9.4f} "
              f"{c.get('max_tracking_err_rad', float('nan')):>8.5f} "
              f"{c.get('blend_window_effective_mean_s', float('nan')):>8.5f}")

    s3 = by_cond.get("S3")
    if s3 and s3.get("valid"):
        print(f"\nS3 stop:")
        print(f"  watchdog activation latency  "
              f"max {s3.get('watchdog_activation_latency_s_max', float('nan')) * 1e3:.2f} ms "
              f"(T_stale {A.condition('S3').stale_timeout_s * 1e3:.0f} ms), "
              f"all within window = "
              f"{s3.get('watchdog_latency_all_within_window')}")
        print(f"  brake attribution            {s3.get('brake_attributions')}")
        print(f"  peak decel commanded/measured "
              f"{s3.get('brake_peak_commanded_decel_rad_s2', float('nan')):.4f} / "
              f"{s3.get('brake_peak_measured_decel_rad_s2', float('nan')):.4f} "
              f"rad/s^2  (budget "
              f"{s3.get('brake_budget_rad_s2', float('nan')):.2f})")
        print(f"  stop displacement max        "
              f"{s3.get('stop_displacement_max_rad', float('nan')):.5f} rad "
              f"(bound 0.02)")
        print(f"  stopping time from trip max  "
              f"{s3.get('stopping_time_from_trip_s_max', float('nan')):.3f} s")
        print(f"  settled / msgs after trip    {s3.get('all_settled')} / "
              f"{s3.get('messages_published_after_trip_total')}")
    print(f"\n  passive publisher-loss qualification: NOT CLAIMED "
          f"(S3 stops the policy, not the publisher)")

    print(f"\nStreaming-rate selection ({rate['rule']}):")
    for cand in rate["candidates"]:
        print(f"  {cand['condition']:5} admissible={cand['admissible']}"
              + ("" if cand["admissible"]
                 else f"  reasons: {'; '.join(cand['reasons'])}"))
    print(f"  SELECTED: {rate['selected'] or 'NO SELECTION'}")

    print(f"\nAcceptance: {acc['verdict']}  "
          f"({acc['n_pass']} PASS, {acc['n_fail']} FAIL, "
          f"{acc['n_undecided']} undecided of {acc['n_gates']})")
    for g in acc["gates"]:
        print(f"  {g['gate']:>2} {g['result']:<9} {g['requirement'][:92]}")

    inv_bad = [r for r in runs if r.get("invariants_all_held") is False]
    if inv_bad:
        print(f"\nADAPTER INVARIANT FAILURES in {len(inv_bad)} run(s):")
        for r in inv_bad:
            print(f"  {r['condition']} rep{r.get('repetition')}: "
                  f"{r.get('invariants_failed')}")

    bad = [r for r in runs if not r.get("usable")]
    if bad:
        print(f"\n{len(bad)} run(s) recorded INVALID:")
        for r in bad:
            print(f"  {r['condition']} rep{r.get('repetition')}: "
                  f"{r.get('invalid_reasons') or r.get('reason')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
