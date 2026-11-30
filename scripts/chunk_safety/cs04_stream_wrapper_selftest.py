#!/usr/bin/env python3
"""CS0.4 PRIMARY -- offline self-test for the three runtime wrappers.

NO SIMULATOR, NO GAZEBO, NO ROS RUNTIME. `rclpy` is imported (the runner
defines a Node subclass, so it must be) but no context is created, nothing is
spun, and no topic is touched.

    python3 scripts/chunk_safety/cs04_stream_wrapper_selftest.py

WHAT THIS ESTABLISHES
    1. The four properties the adapter must never violate, proved
       EXHAUSTIVELY rather than by argument:
         * it cannot indefinitely replay stale commands;
         * it cannot automatically rearm after a timeout;
         * it cannot publish invalid or nonfinite trajectories;
         * it cannot exceed its declared per-joint command bounds.
    2. That cs04_stream_analyze.py recovers the right answer from evidence
       whose answer is known BY CONSTRUCTION, including the watchdog latency,
       the effective blend window, the jitter distribution, the stop
       displacement, and the active-versus-passive brake attribution.
    3. That each acceptance gate FAILS when the thing it gates is broken --
       a gate that cannot fail is not a gate.
    4. That the analyser does NOT mark its own out-of-scope gates PASS: a
       perfectly clean synthetic campaign still reads INCOMPLETE until the
       live preflight and the regression supply gates 5, 6, 9 and 10.

WHAT IT ESTABLISHES NOTHING ABOUT
    The controller. The synthetic evidence below is generated from the same
    model the analyser is being tested against, so the model cannot be
    falsified by it -- exactly the caveat cs04_pipeline_test.py carries for
    the supplementary campaign. It tests the ANALYSIS and the WRAPPERS. Only a
    live campaign can establish how joint_trajectory_controller responds to a
    rolling stream, and if a live result disagrees with anything here, THE
    LIVE RESULT WINS.
"""

from __future__ import annotations

import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_analyze as A3
import cs04_analyze as A4
import cs04_common as C
import cs04_stream_adapter as A
import cs04_stream_analyze as SA
import cs04_stream_campaign as SC
import cs04_stream_run_condition as SR

CHECKS = 0
FAILURES: list[str] = []


def ck(desc: str, ok: bool, extra: str = "") -> None:
    global CHECKS
    CHECKS += 1
    if ok:
        print(f"  [ok ] {desc}" + (f"  ({extra})" if extra else ""))
    else:
        print(f"  [FAIL] {desc}" + (f"  ({extra})" if extra else ""))
        FAILURES.append(desc)


def near(a, b, tol: float = 1e-9) -> bool:
    try:
        return abs(a - b) <= tol
    except TypeError:
        return False


def head(title: str) -> None:
    print(f"\n{title}:")


P0 = C.load_p0()
N = C.N


# ==========================================================================
# 0. Fixtures: drive the real adapter offline, then synthesise the telemetry
#    a live run of it would have produced.
# ==========================================================================

def drive(cfg: A.StreamConfig, stop_after: float | None = None,
          tmax: float | None = None, ref_from_t=None
          ) -> tuple[A.RollingAdapter, A.ReferencePolicySource]:
    """Run the adapter on a synthetic clock, exactly as the adapter's own
    self-test does: injected clock, injected policy, no ROS."""
    tick_dt = cfg.t_ctrl_s
    # Publication spans the MOTION, not the recording window: the runner stops
    # ticking the adapter at motion_t = MOTION_T_S, which is what makes the
    # contract's 501 and 1001 message counts right. Driving to
    # MOTION_T_S + RUN_TRAILING_S here would publish 576 and 1151 instead and
    # the offline fixture would stop matching the live runner.
    tmax = tmax if tmax is not None else A.MOTION_T_S
    src = A.ReferencePolicySource(P0, cfg, stop_emitting_after_s=stop_after)
    cell = {"t": 0.0}
    fn = (lambda: ref_from_t(cell["t"])) if ref_from_t is not None else None
    ad = A.RollingAdapter(cfg, P0, ref_state_fn=fn)
    ad.arm(0.0)
    for k in range(int(round(tmax / tick_dt)) + 1):
        t = k * tick_dt
        cell["t"] = t
        if src.due(t):
            ad.ingest(src.emit(t, t))
        ad.tick(t, t)
        if ad.state == A.STATE_STOPPED:
            # Keep ticking past the stop: the silence is part of what is tested.
            for j in range(1, 1750):          # 3.5 s at 2 ms
                ad.tick(t + j * tick_dt, t + j * tick_dt)
            break
    return ad, src


# The planted adoption latency: ONE control period. That makes the expected
# effective blend window exactly lookahead + t_ctrl, which is the quantity
# contract section 0 is about, and makes it checkable to the nanosecond.
SYNTH_ADOPTION_LATENCY_S = C.CONTROL_PERIOD_S
SYNTH_JITTER_CYCLE_S = (0.0, 0.0004, -0.0002, 0.0009, 0.0001)
SYNTH_TRACK_ERR_RAD = 0.0031
SYNTH_STOP_DISPLACEMENT_RAD = 0.0065


def _cs_row(sim: float, tfs: float, rp, rv, ra, fp, fv) -> tuple:
    """One controller_state row in cs04_common.write_cs_csv's tuple shape.

    error.velocities is written as all-zero because that is what this
    controller was MEASURED to do (CS0.3), and the analyser asserts it and
    then excludes it. Writing anything else here would test the wrong thing.
    """
    z = tuple([0.0] * N)
    return (sim, sim, tfs, tfs, tuple(rp), tuple(rv), tuple(ra),
            tuple(fp), tuple(fv),
            tuple(fp[i] - rp[i] for i in range(N)), z, tuple(fp),
            N, N, N, 0, N, N, 0, N, N, 0, N, 0, 0)


def synth_run(run_dir: Path, cond_name: str, rep: int, *,
              break_reset_for_seq: int | None = None,
              planted_jitter_scale: float = 1.0,
              passive_tail_entered: bool = False,
              extra_after_trip: int = 0) -> dict:
    """Write one synthetic run's evidence, with the answer known by design.

    The published-message list comes from the REAL adapter driven offline, so
    the message count, the stop, and the watchdog trip are the adapter's own
    behaviour and not a fiction. Only the controller telemetry is synthesised,
    and it is synthesised to be exactly consistent with those messages:

      * reference.time_from_start restarts at every adoption, one control
        period after the publication -> one reset per message, nothing else;
      * reference.{pos,vel,acc} follow the quintic reference, so the seam
        acceleration content is the reference's own and the planted answer is
        "no measurable seam" (contract Prediction 1);
      * feedback lags the reference by a fixed SYNTH_TRACK_ERR_RAD;
      * after a stop, measured velocity decays to zero and the measured
        position lands SYNTH_STOP_DISPLACEMENT_RAD away.
    """
    cfg = A.condition(cond_name)
    stop_after = A.S3_UPSTREAM_STOPS_AT_S if cond_name == "S3" else None
    ad, src = drive(cfg, stop_after=stop_after)
    run_dir.mkdir(parents=True, exist_ok=True)
    tag = f"{cond_name}_rep{rep}"

    # ---- the published-message records, in the runner's own format ------
    published: list[dict] = []
    pub_timing: list[dict] = []
    for i, m in enumerate(ad.published):
        slot = (m.guards or {}).get("slot_s", m.publish_time_s)
        jit = (SYNTH_JITTER_CYCLE_S[i % len(SYNTH_JITTER_CYCLE_S)]
               * planted_jitter_scale) if m.kind == A.KIND_TRACK else 0.0
        pub_sim = m.publish_time_s + jit
        published.append(dict(
            seq=m.seq, kind=m.kind, publish_sim_s=pub_sim,
            publish_wall_monotonic_s=pub_sim, publish_call_duration_s=1e-5,
            motion_t_s=m.publish_time_s, header_stamp_s=0.0,
            n_points=m.n_points,
            first_time_from_start_s=m.points[0].time_from_start_s,
            last_time_from_start_s=m.points[-1].time_from_start_s,
            anchor_source=m.anchor_source,
            upstream_seqs=list(m.upstream_seqs), guards=dict(m.guards),
            first_positions=list(m.points[0].positions),
            first_velocities=list(m.points[0].velocities),
            last_positions=list(m.points[-1].positions),
            last_velocities=list(m.points[-1].velocities)))
        if m.kind == A.KIND_TRACK:
            pub_timing.append(dict(seq=m.seq, publish_sim_s=pub_sim,
                                   slot_sim_s=slot, jitter_s=pub_sim - slot,
                                   skipped_slots=0,
                                   publish_wall_monotonic_s=pub_sim))

    # ---- adoption schedule: one reset per message -----------------------
    adoptions = [(p["publish_sim_s"] + SYNTH_ADOPTION_LATENCY_S, p)
                 for p in published]
    if break_reset_for_seq is not None:
        adoptions = [a for a in adoptions
                     if a[1]["seq"] != break_reset_for_seq]

    stop_rec = next((p for p in published if p["kind"] == A.KIND_STOP), None)
    t_end = (adoptions[-1][0] + cfg.stop_ramp_s + 1.2 if stop_rec
             else C.MOTION_T_S + C.RUN_TRAILING_S)

    # Index of the LAST TRACK adoption before the stop. The MIXED case is a
    # statement about how far into THAT message the controller had got when
    # the stop replaced it -- not about the stop message itself.
    last_track_ai = None
    for i, (_, p) in enumerate(adoptions):
        if p["kind"] == A.KIND_TRACK:
            last_track_ai = i

    # Before the first adoption the controller is still sampling the HOME
    # trajectory, so reference.time_from_start is already well advanced. That
    # matters: without a pre-adoption sample the FIRST message's adoption has
    # no preceding value to decrease from, and a reset-based detector would
    # correctly report "no reset" for it. Condition S0 publishes exactly one
    # message, so without this the single most important baseline run would
    # look like a detection failure.
    HOME_TFS_BASE_S = 3.0

    # ---- controller_state at 500 Hz -------------------------------------
    cs_rows: list[tuple] = []
    js_rows: list[tuple] = []
    k = 0
    ai = -1          # index of the active message
    t_adopt = 0.0
    stop_adopt_t = None
    n_samples = int(round(t_end / C.CONTROL_PERIOD_S))
    for s in range(n_samples + 1):
        sim = s * C.CONTROL_PERIOD_S
        while k < len(adoptions) and adoptions[k][0] <= sim + 1e-12:
            ai = k
            t_adopt = adoptions[k][0]
            if adoptions[k][1]["kind"] == A.KIND_STOP:
                stop_adopt_t = t_adopt
            k += 1
        if ai < 0:
            # Still on the home trajectory: an advanced, increasing tfs.
            pref, vref, aref = C.reference_state(0.0, P0)
            fp = [pref[i] + SYNTH_TRACK_ERR_RAD for i in range(N)]
            cs_rows.append(_cs_row(sim, HOME_TFS_BASE_S + sim, pref, vref,
                                   aref, fp, list(vref)))
            js_rows.append((sim, sim, tuple(fp), tuple(vref), N, 0))
            continue
        active = adoptions[ai][1]
        tfs = sim - t_adopt
        if passive_tail_entered and ai == last_track_ai:
            # Plant the MIXED case on the OUTGOING message: make it look as
            # though the controller had already run into that message's own
            # brake tail by the time the stop replaced it.
            tfs = cfg.lookahead_s + cfg.track_horizon_s + 0.010

        if stop_adopt_t is not None and sim >= stop_adopt_t:
            # braking: the brake shape's own velocity and acceleration
            tau = min(1.0, max(0.0, (sim - stop_adopt_t - cfg.stop_lookahead_s)
                               / cfg.stop_ramp_s))
            _, d1, d2 = A.brake_g(tau)
            v0 = C.reference_state(A.S3_UPSTREAM_STOPS_AT_S, P0)[1]
            vref = [x * d1 for x in v0]
            aref = [x * d2 / cfg.stop_ramp_s for x in v0]
            s_at_stop = C.quintic_s(A.S3_UPSTREAM_STOPS_AT_S / C.MOTION_T_S)[0]
            pref = [P0[i] + C.DELTA[i] * s_at_stop
                    + SYNTH_STOP_DISPLACEMENT_RAD
                    * (1.0 if C.DELTA[i] > 0 else -1.0) * tau
                    for i in range(N)]
        else:
            mt = min(sim, C.MOTION_T_S)
            pref, vref, aref = C.reference_state(mt, P0)
        fp = [pref[i] + SYNTH_TRACK_ERR_RAD for i in range(N)]
        fv = list(vref)
        cs_rows.append(_cs_row(sim, tfs, pref, vref, aref, fp, fv))
        js_rows.append((sim, sim, tuple(fp), tuple(fv), N, 0))
        _ = active

    C.write_cs_csv(run_dir / f"{tag}_controller_state.csv", cs_rows)
    C.write_js_csv(run_dir / f"{tag}_joint_states.csv", js_rows)
    C.write_cs_csv(run_dir / f"{tag}_quiescent_controller_state.csv",
                   cs_rows[:250])
    C.write_js_csv(run_dir / f"{tag}_quiescent_joint_states.csv", js_rows[:250])
    C.save_json(run_dir / f"{tag}_published_messages.json",
                dict(condition=cond_name, repetition=rep, t0_sim_s=0.0,
                     messages=published))
    C.save_json(run_dir / f"{tag}_upstream_chunks.json",
                dict(condition=cond_name, repetition=rep,
                     chunks=[dict(seq=c.seq, ingest_sim_s=c.ingest_time_s,
                                  motion_t_s=c.ingest_time_s, t0_s=c.t0_s,
                                  t_end_s=c.t_end_s, n_points=c.n)
                             for c in src.emitted]))
    C.save_json(run_dir / f"{tag}_loopback.json",
                dict(condition=cond_name, repetition=rep,
                     messages=[dict(arrival_sim_s=p["publish_sim_s"],
                                    n_points=p["n_points"])
                               for p in published]))
    C.save_json(run_dir / f"{tag}_adapter_summary.json", ad.summary())
    C.save_json(run_dir / f"{tag}_watchdog_log.json", [])

    settle = None
    if stop_rec is not None and stop_adopt_t is not None:
        t_settled = stop_adopt_t + cfg.stop_lookahead_s + cfg.stop_ramp_s + 0.10
        settle = dict(settled=True, elapsed_wall_s=0.6,
                      t_start_sim_s=stop_rec["publish_sim_s"],
                      t_settled_sim_s=t_settled,
                      settle_duration_sim_s=t_settled - stop_rec["publish_sim_s"],
                      t_first_below_velocity_tolerance_sim_s=t_settled - 0.08,
                      hold_s=C.SETTLE_HOLD_S,
                      pos_tol_rad=C.SETTLE_POS_TOL_RAD,
                      vel_tol_rad_s=C.SETTLE_VEL_TOL_RAD_S,
                      timeout_s=cfg.stop_ramp_s + 1.0,
                      max_pos_err_rad=2e-4, max_abs_vel_rad_s=3e-4)

    record = dict(
        milestone="CS0.4-primary",
        contract="docs/chunk_safety/CS04_STREAMING_CONTRACT.md",
        condition=cond_name, audit_label=A.AUDIT_LABEL.get(cond_name),
        condition_role=cfg.role, repetition=rep, p0=P0, delta=list(C.DELTA),
        contract_snapshot=A.contract_snapshot(cfg),
        upstream_stop_emitting_after_s=stop_after,
        aborted=False, abort_reason=None, invalid_reasons=[],
        home_settle=dict(settled=True, elapsed_s=2.1),
        t0_sim_s=0.0,
        messages_published=len(published),
        messages_track=sum(1 for p in published if p["kind"] == A.KIND_TRACK),
        messages_stop=sum(1 for p in published if p["kind"] == A.KIND_STOP),
        messages_whole=sum(1 for p in published if p["kind"] == A.KIND_WHOLE),
        messages_seen_on_wire=len(published),
        upstream_chunks_ingested=len(src.emitted),
        anchor_sources={"analytic_reference_LAST_RESORT": len(published)},
        publication_timing=pub_timing,
        publication_jitter_max_abs_s=max(
            (abs(p["jitter_s"]) for p in pub_timing), default=0.0),
        publication_jitter_tolerance_s=cfg.jitter_tolerance_s(),
        publication_slots_skipped=0,
        adapter_refusals=list(ad.refused),
        adapter_state=ad.state,
        watchdog_ticks=ad.watchdog.n_ticks,
        tripped=ad.trip is not None,
        trip_state=None if ad.trip is None else ad.trip.state,
        trip_sim_s=None if ad.trip is None else ad.trip.now_s,
        trip_motion_t_s=ad.trip_motion_t,
        trip_upstream_age_s=None if ad.trip is None else ad.trip.upstream_age_s,
        trip_detail=None if ad.trip is None else ad.trip.detail,
        stop_published_sim_s=(stop_rec or {}).get("publish_sim_s"),
        stop_target_rad=ad.stop_target,
        messages_published_after_trip=extra_after_trip,
        post_trip_silence_watch=(
            dict(watch_s=1.2, adapter_ticks=1749,
                 messages_returned_after_stop=extra_after_trip,
                 adapter_state=ad.state,
                 watchdog_rearmed=ad.watchdog.trip is None)
            if stop_rec else None),
        stop_settle=settle,
        controller_state_samples=len(cs_rows),
        joint_states_samples=len(js_rows),
        quiescent_cs_samples=250, quiescent_js_samples=250,
        max_abs_tracking_error_rad=SYNTH_TRACK_ERR_RAD,
        max_abs_tracking_error_joint=C.ARM_JOINTS[0],
        max_abs_measured_vel_rad_s=max(C.reference_peaks()["peak_abs_vel_rad_s"]),
        max_abs_measured_vel_joint=C.ARM_JOINTS[5],
        abort_meas_vel_primary_rad_s=cfg.abort_meas_vel_rad_s,
        abort_meas_vel_backstop_rad_s=A.ABORT_MEAS_VEL_BACKSTOP_RAD_S,
        abort_tracking_err_rad=C.ABORT_TRACKING_ERR_RAD,
        final_posture=list(js_rows[-1][2]),
        final_posture_max_err_rad=SYNTH_TRACK_ERR_RAD,
        final_posture_judged=(cond_name != "S3"),
        final_posture_within_goal_tol=(None if cond_name == "S3" else True),
        evidence_files=dict(
            controller_state=f"{tag}_controller_state.csv",
            joint_states=f"{tag}_joint_states.csv",
            quiescent_controller_state=f"{tag}_quiescent_controller_state.csv",
            quiescent_joint_states=f"{tag}_quiescent_joint_states.csv",
            published_messages=f"{tag}_published_messages.json",
            upstream_chunks=f"{tag}_upstream_chunks.json",
            loopback=f"{tag}_loopback.json",
            adapter_summary=f"{tag}_adapter_summary.json",
            watchdog_log=f"{tag}_watchdog_log.json"),
    )
    C.save_json(run_dir / "run_record.json", record)
    return record


# ==========================================================================
# 1. The three wrappers exist, import, and reuse rather than duplicate
# ==========================================================================

def test_wrappers_exist_and_reuse() -> None:
    head("1. The three runtime wrappers: present, and built on what exists")
    import cs04_campaign as K
    import cs04_run_condition as R4

    ck("cs04_stream_run_condition exposes StreamRunnerNode and run_one",
       hasattr(SR, "StreamRunnerNode") and callable(SR.run_one))
    ck("cs04_stream_campaign exposes main()", callable(SC.main))
    ck("cs04_stream_analyze exposes analyse_run, aggregate_condition, "
       "acceptance",
       callable(SA.analyse_run) and callable(SA.aggregate_condition)
       and callable(SA.acceptance))

    ck("the runner SUBCLASSES the supplementary telemetry node rather than "
       "copying it",
       issubclass(SR.StreamRunnerNode, R4.RunnerNode),
       "so the two campaigns cannot sample the controller differently")
    for meth in ("spin", "measured", "settle", "reference_now", "publish",
                 "hold_here"):
        ck(f"inherited unchanged: RunnerNode.{meth}",
           getattr(SR.StreamRunnerNode, meth) is getattr(R4.RunnerNode, meth))
    for meth in ("reference_pos_vel", "publish_stream", "settle_stop"):
        ck(f"added by the primary runner: {meth}",
           meth in SR.StreamRunnerNode.__dict__)

    ck("the campaign reuses cs04_campaign.Session", SC.K.Session is K.Session)
    ck("the campaign reuses cs04_campaign.bring_up", SC.K.bring_up is K.bring_up)
    ck("the campaign reuses cs04_campaign.strays", SC.K.strays is K.strays)
    ck("the analyser reuses cs03_analyze's reviewed CSV loaders",
       SA.A3.load_cs is A3.load_cs and SA.A3.load_js is A3.load_js)

    ck("the runner rejects a SUPPLEMENTARY label", _runner_rejects("B1"))
    ck("the runner rejects an unknown label", _runner_rejects("S9"))
    ck("the primary matrix is still exactly S0-S3",
       A.CONDITIONS == ("S0", "S1", "S2", "S3"), str(A.CONDITIONS))
    ck("the supplementary matrix is untouched: still nine conditions",
       len(C.CONDITION_LIST) == 9 and C.CONDITIONS[0] == "B0",
       f"{C.CONDITIONS}")
    ck("the two label namespaces stay disjoint",
       not (set(A.CONDITIONS) & set(C.CONDITIONS)))


def _runner_rejects(name: str) -> bool:
    try:
        A.condition(name)
        return False
    except KeyError:
        return True


# ==========================================================================
# 2. "cannot publish invalid or nonfinite trajectories" -- all five cases
# ==========================================================================

def _poison(msg: A.StreamMessage, idx: int, field: str, value) -> A.StreamMessage:
    import copy
    m = copy.deepcopy(msg)
    pt = m.points[idx]
    pos, vel = list(pt.positions), list(pt.velocities)
    if field == "positions":
        pos[0] = value
    else:
        vel[0] = value
    m.points[idx] = C.ChunkPoint(time_from_start_s=pt.time_from_start_s,
                                 positions=pos, velocities=vel)
    return m


def test_nonfinite_refusal() -> None:
    head("2. Nonfinite and malformed commands are REFUSED, in both layers")
    cfg = A.condition("S1")
    ad = A.RollingAdapter(cfg, P0)
    ad.arm(0.0)
    clean = ad.build_stop_message(0.0, 1.0)
    anchor = (list(P0), [0.0] * N)

    g = A.validate_message(clean, P0, cfg, *anchor)
    ck("a clean stop message passes every guard", not g["violations"],
       str(g["violations"][:1]))
    ck("the clean message reports zero nonfinite values",
       g.get("nonfinite_or_malformed_values") == 0)
    ck("the wire-boundary guard passes it too",
       not SR.nonfinite_violations(clean))

    mid = max(1, len(clean.points) // 2)
    cases = [
        ("NaN in a mid-message position", mid, "positions", float("nan")),
        ("NaN in a mid-message velocity", mid, "velocities", float("nan")),
        ("inf in a mid-message position", mid, "positions", float("inf")),
        ("inf in a mid-message velocity", mid, "velocities", float("inf")),
        ("NaN in the TERMINAL velocity", len(clean.points) - 1, "velocities",
         float("nan")),
    ]
    for label, idx, field, val in cases:
        bad = _poison(clean, idx, field, val)
        gv = A.validate_message(bad, P0, cfg, *anchor)
        ck(f"validate_message REFUSES: {label}", bool(gv["violations"]),
           f"{len(gv['violations'])} violation(s)")
        ck(f"the refusal names it as nonfinite, not as a bounds breach: "
           f"{label}",
           gv.get("nonfinite_or_malformed_values", 0) >= 1,
           "a bounds check cannot be relied on to catch a NaN: every bound is "
           "an inequality, and an inequality against NaN is False")
        ck(f"the wire-boundary guard also refuses: {label}",
           bool(SR.nonfinite_violations(bad)))

    # malformed point: a guard that raises reports nothing
    import copy
    short = copy.deepcopy(clean)
    short.points[mid] = C.ChunkPoint(
        time_from_start_s=short.points[mid].time_from_start_s,
        positions=[0.1, 0.2], velocities=[0.0])
    try:
        gv = A.validate_message(short, P0, cfg, *anchor)
        raised = False
    except Exception:
        gv, raised = {"violations": []}, True
    ck("a malformed point is REFUSED, and the guard does not raise",
       (not raised) and bool(gv["violations"]),
       "a guard that crashes is a guard that reports nothing")
    ck("the wire-boundary guard refuses a malformed point",
       bool(SR.nonfinite_violations(short)))

    nonfinite_t = copy.deepcopy(clean)
    nonfinite_t.points[mid] = C.ChunkPoint(
        time_from_start_s=float("nan"),
        positions=list(clean.points[mid].positions),
        velocities=list(clean.points[mid].velocities))
    ck("a nonfinite time_from_start is refused by both layers",
       bool(A.validate_message(nonfinite_t, P0, cfg, *anchor)["violations"])
       and bool(SR.nonfinite_violations(nonfinite_t)))

    # The guard is not merely a report: _emit must RAISE and not publish.
    ad2 = A.RollingAdapter(cfg, P0)
    ad2.arm(0.0)
    poisoned = _poison(ad2.build_stop_message(0.0, 1.0), mid, "velocities",
                       float("nan"))
    try:
        ad2._emit(poisoned, 1.0)
        refused = False
    except A.MessageRefused:
        refused = True
    ck("a poisoned message is never appended to `published`",
       refused and not ad2.published,
       "_emit raises MessageRefused and records the refusal")
    ck("the refusal is RECORDED and cannot vanish", len(ad2.refused) == 1)


# ==========================================================================
# 3. The other three invariants, proved against the driven adapter
# ==========================================================================

def test_invariants_offline() -> None:
    head("3. The adapter cannot replay stale commands, rearm itself, or "
         "exceed its bounds")
    cfg = A.condition("S3")
    ad, src = drive(cfg, stop_after=A.S3_UPSTREAM_STOPS_AT_S)

    ck("S3 trips, on upstream staleness and not on anything else",
       ad.trip is not None and ad.trip.state == A.TRIP_UPSTREAM_STALE,
       None if ad.trip is None else ad.trip.state)
    ck("exactly ONE stop message is published",
       sum(1 for m in ad.published if m.kind == A.KIND_STOP) == 1)
    ck("the stop is the LAST message published, ever",
       ad.published[-1].kind == A.KIND_STOP)
    ck("3.5 s of further ticks after the stop publish nothing",
       ad.state == A.STATE_STOPPED
       and sum(1 for m in ad.published if m.kind == A.KIND_STOP) == 1)

    # A FRESH chunk after the trip must not restart publication: that is the
    # "no auto-rearm" property, and it is the one a naive watchdog gets wrong.
    before = len(ad.published)
    t = ad.published[-1].publish_time_s + 1.0
    ad.ingest(src.emit(t, t))
    for j in range(500):
        ad.tick(t + j * cfg.t_ctrl_s, t + j * cfg.t_ctrl_s)
    ck("a FRESH upstream chunk after the trip does not restart publication",
       len(ad.published) == before,
       "a source that went quiet and came back is a fault to report, not one "
       "to absorb mid-motion")
    ck("the watchdog trip is still latched", ad.watchdog.trip is not None)
    ck("rearm() is caller-only and was not called",
       ad.state == A.STATE_STOPPED)

    # Explicit rearm DOES recover -- otherwise the latch would be a dead end.
    ad.rearm(t + 2.0)
    ck("an EXPLICIT rearm() clears the latch",
       ad.watchdog.trip is None and ad.state == A.STATE_ARMED)

    # ---- bounds, over every message of every streamed condition --------
    for name in ("S0", "S1", "S2", "S3"):
        c = A.condition(name)
        a, _ = drive(c, stop_after=(A.S3_UPSTREAM_STOPS_AT_S
                                    if name == "S3" else None))
        worst_v = max(((m.guards or {}).get("max_abs_commanded_vel_rad_s") or 0.0)
                      for m in a.published)
        worst_p = max(((m.guards or {}).get("max_abs_commanded_pos_rad") or 0.0)
                      for m in a.published)
        nonf = sum(((m.guards or {}).get("nonfinite_or_malformed_values") or 0)
                   for m in a.published)
        ck(f"{name}: every commanded velocity inside the verified pi rad/s",
           worst_v <= A.JOINT_VEL_LIMIT_RAD_S,
           f"max {worst_v:.6f} rad/s = {worst_v / A.JOINT_VEL_LIMIT_RAD_S:.2%} "
           f"of the limit")
        ck(f"{name}: every commanded position inside |q| <= 2*pi",
           worst_p <= A.LIMIT_POS_RAD)
        ck(f"{name}: no nonfinite value on any published message", nonf == 0)
        ck(f"{name}: no refusals and no guard violation on any published "
           f"message", not a.refused
           and not any((m.guards or {}).get("violations") for m in a.published))

    # The live verifier must AGREE with the offline proof on real evidence.
    tmp = Path(tempfile.mkdtemp(prefix="cs04stream_inv_"))
    try:
        rec = synth_run(tmp / "S3_rep1", "S3", 1)
        pub = json.loads((tmp / "S3_rep1" /
                          rec["evidence_files"]["published_messages"]
                          ).read_text())["messages"]
        up = json.loads((tmp / "S3_rep1" /
                         rec["evidence_files"]["upstream_chunks"]
                         ).read_text())["chunks"]
        inv = SA.verify_adapter_invariants(rec, pub, up, A.condition("S3"))
        ck("the live verifier holds all invariants on clean evidence",
           inv["all_held"], f"{inv['n_held']}/{inv['n_invariants']}")
        ck("the live verifier checks all four required properties",
           inv["n_invariants"] >= 7, f"{inv['n_invariants']} checks")

        # Mutate: one message published after the trip.
        bad = dict(rec, messages_published_after_trip=1)
        bad["post_trip_silence_watch"] = dict(
            rec["post_trip_silence_watch"], messages_returned_after_stop=1)
        inv2 = SA.verify_adapter_invariants(bad, pub, up, A.condition("S3"))
        ck("the verifier FAILS when a message follows the trip",
           not inv2["all_held"]
           and "no_publication_after_trip" in inv2["failed"],
           str(inv2["failed"]))

        # Mutate: the adapter looks auto-rearmed.
        bad3 = dict(rec)
        bad3["post_trip_silence_watch"] = dict(
            rec["post_trip_silence_watch"], watchdog_rearmed=True,
            adapter_state=A.STATE_STREAMING)
        inv3 = SA.verify_adapter_invariants(bad3, pub, up, A.condition("S3"))
        ck("the verifier FAILS on an apparent auto-rearm",
           "no_auto_rearm_after_trip" in inv3["failed"], str(inv3["failed"]))

        # Mutate: a published message carries a guard violation.
        pub4 = [dict(p) for p in pub]
        pub4[3]["guards"] = dict(pub4[3]["guards"], violations=["planted"])
        inv4 = SA.verify_adapter_invariants(rec, pub4, up, A.condition("S3"))
        ck("the verifier FAILS when a published message carries a violation",
           "no_published_message_carried_a_guard_violation" in inv4["failed"],
           str(inv4["failed"]))

        # Mutate: a stale-sourced message.
        pub5 = [dict(p) for p in pub]
        for p in pub5:
            if p["kind"] == A.KIND_TRACK:
                p["publish_sim_s"] = p["publish_sim_s"] + 10.0
                break
        inv5 = SA.verify_adapter_invariants(rec, pub5, up, A.condition("S3"))
        ck("the verifier FAILS on a message built from stale upstream data",
           "no_message_built_from_stale_upstream" in inv5["failed"],
           str(inv5["failed"]))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ==========================================================================
# 4. The windowing bug that reusing CS0.3's seam window would have caused
# ==========================================================================

def test_bracketing_vs_cs03_window() -> None:
    head("4. Seam attribution at streaming rates: the reuse that would have "
         "been wrong")
    tmp = Path(tempfile.mkdtemp(prefix="cs04stream_win_"))
    try:
        rec = synth_run(tmp / "S2_rep1", "S2", 1)
        d = tmp / "S2_rep1"
        cs = A3.load_cs(d / rec["evidence_files"]["controller_state"])
        pub = json.loads((d / rec["evidence_files"]["published_messages"]
                          ).read_text())["messages"]

        ck("S2's publication interval is 10 ms", near(A.condition("S2").t_pub_s,
                                                      0.010))
        ck("CS0.3's seam window is 100 ms wide, so it spans 10 S2 publications",
           near(C.SEAM_WINDOW_PRE_S + C.SEAM_WINDOW_POST_S, 0.100),
           f"[-{C.SEAM_WINDOW_PRE_S}, +{C.SEAM_WINDOW_POST_S}] s")

        # The defect is not that CS0.3's window finds too FEW resets -- it
        # finds one per message. It is that it finds the WRONG one. The window
        # opens SEAM_WINDOW_PRE_S = 0.020 s BEFORE the publication, which at
        # S2's 0.010 s interval is two publications earlier, so the first reset
        # it meets belongs to a message published ~0.018 s before the one being
        # analysed. The symptom is unmistakable and impossible: an adoption
        # that PRECEDES its own publication, i.e. a negative adoption latency.
        probe = pub[20:28]
        cs03_hits = [A4.seam_samples(cs, p["publish_sim_s"]) for p in probe]
        negative = [(p["seq"], cs["t"][h] - p["publish_sim_s"])
                    for p, h in zip(probe, cs03_hits) if h is not None
                    and cs["t"][h] < p["publish_sim_s"] - 1e-9]
        ck("CS0.3's window MISATTRIBUTES at S2: it returns adoptions that "
           "PRECEDE their own publication",
           len(negative) == len(probe),
           f"{len(negative)}/{len(probe)} probe messages, worst latency "
           f"{min((d for _, d in negative), default=0.0) * 1e3:.1f} ms -- an "
           f"adoption cannot happen before the message exists")

        resets = SA.reset_indices(cs)
        brackets = []
        for i, p in enumerate(probe):
            hi = (pub[20 + i + 1]["publish_sim_s"]
                  if 20 + i + 1 < len(pub) else p["publish_sim_s"] + 1.0)
            brackets.append(SA.adoption_index(cs, p["publish_sim_s"], hi,
                                              resets))
        distinct_new = len({h for h in brackets if h is not None})
        ck("the bracketed attribution is ONE-TO-ONE at S2",
           distinct_new == len(probe) and all(h is not None for h in brackets),
           f"{len(probe)} messages -> {distinct_new} distinct sample(s)")
        ck("the bracketed indices are strictly increasing",
           all(brackets[i] < brackets[i + 1] for i in range(len(brackets) - 1)))
        ck("the bracketed attribution never returns a negative adoption "
           "latency",
           all(cs["t"][h] >= p["publish_sim_s"] - 1e-9
               for p, h in zip(probe, brackets) if h is not None))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ==========================================================================
# 5. The quantile the S2 jitter gate turns on
# ==========================================================================

def test_quantile() -> None:
    head("5. The jitter quantile")
    ck("p99 of 1..100 is 99.01", near(SA.quantile(list(range(1, 101)), 0.99),
                                      99.01, 1e-9))
    ck("p50 of 1..101 is the median", near(SA.quantile(list(range(1, 102)), 0.5),
                                           51.0))
    ck("a single sample is its own p99", near(SA.quantile([0.004], 0.99), 0.004))
    ck("an empty sample is NaN, never 0.0", math.isnan(SA.quantile([], 0.99)),
       "0.0 would read as a perfect jitter result on missing data")
    ck("p99 ignores None and NaN rather than treating them as zero",
       near(SA.quantile([1.0, None, float('nan'), 1.0], 0.99), 1.0))
    ck("p100 is the maximum", near(SA.quantile([1.0, 5.0, 2.0], 1.0), 5.0))


# ==========================================================================
# 6. End to end: the analyser recovers an answer known by construction
# ==========================================================================

def test_analysis_recovers_known_answers() -> None:
    head("6. End-to-end analysis of synthetic evidence with a known answer")
    tmp = Path(tempfile.mkdtemp(prefix="cs04stream_e2e_"))
    try:
        for name in ("S0", "S1", "S3"):
            cfg = A.condition(name)
            rec = synth_run(tmp / f"{name}_rep1", name, 1)
            out = SA.analyse_run(tmp / f"{name}_rep1")

            ck(f"{name}: the run is recorded VALID on clean evidence",
               out["usable"], str(out["invalid_reasons"][:2]))
            ck(f"{name}: every published message's adoption is found",
               out["adoptions_without_reset"] == 0
               and out["adoptions_with_reset"] == out["messages_published"],
               f"{out['adoptions_with_reset']}/{out['messages_published']}")
            ck(f"{name}: no adoption bracket overlaps another",
               out["adoption"]["brackets_overlapping"] == 0)
            # The planted latency is one control period, but the reset can
            # only be SEEN on the 500 Hz sample grid, and the planted jitter
            # puts publications off that grid. The recovered latency must
            # therefore lie between the planted value and the planted value
            # plus one sample plus the worst jitter -- i.e. be fully explained
            # by quantisation. Asserting exact equality would be asserting
            # that a 500 Hz observer can resolve an off-grid instant.
            worst_jit = max((abs(p["jitter_s"])
                             for p in rec["publication_timing"]), default=0.0)
            lat_lo = SYNTH_ADOPTION_LATENCY_S
            lat_hi = SYNTH_ADOPTION_LATENCY_S + C.CONTROL_PERIOD_S + worst_jit
            ck(f"{name}: the planted adoption latency is recovered, to within "
               f"sample quantisation",
               lat_lo - 1e-9 <= out["adoption_latency_median_s"] <= lat_hi + 1e-9,
               f"{out['adoption_latency_median_s'] * 1e3:.3f} ms in "
               f"[{lat_lo * 1e3:.3f}, {lat_hi * 1e3:.3f}] ms")

            # THE quantity contract section 0 is about.
            want_dt = cfg.lookahead_s + C.CONTROL_PERIOD_S
            ck(f"{name}: the EFFECTIVE blend window is the LOOKAHEAD "
               f"(+1 control period), not the waypoint spacing",
               near(out["blend_window_effective_mean_s"], want_dt, 1e-6),
               f"{out['blend_window_effective_mean_s'] * 1e3:.3f} ms, "
               f"expected {want_dt * 1e3:.3f}; waypoint spacing is "
               f"{cfg.t_policy_sample_s * 1e3:.0f} ms -- a 10x confusion and "
               f"a 100x error in predicted seam")

            if cfg.streamed:
                ck(f"{name}: the MEASURED publication rate recovers the "
                   f"configured one",
                   near(out["measured_pub_rate_hz"], cfg.pub_rate_hz, 0.5),
                   f"{out['measured_pub_rate_hz']:.3f} Hz vs "
                   f"{cfg.pub_rate_hz:.0f} Hz configured")
                want_p99 = SA.quantile(
                    [abs(p["jitter_s"]) for p in rec["publication_timing"]],
                    0.99)
                ck(f"{name}: the planted jitter p99 is recovered exactly",
                   near(out["jitter_p99_s"], want_p99, 1e-12),
                   f"{out['jitter_p99_s'] * 1e6:.1f} us")
                ck(f"{name}: the planted jitter is inside the gate",
                   out["jitter_p99_s"] <= out["jitter_tolerance_s"])
                ck(f"{name}: no publication gap on evenly planted publication",
                   out["publication_gap_count"] == 0)
            else:
                ck("S0: exactly one message and therefore zero seams",
                   out["messages_published"] == 1
                   and out["seams_expected"] == 0)

            ck(f"{name}: error.velocities asserted identically zero, then "
               f"excluded",
               out["error_velocities_identically_zero"] is True)
            ck(f"{name}: all adapter invariants hold", out["invariants_all_held"])
            ck(f"{name}: passive publisher-loss qualification is NOT claimed",
               out["passive_publisher_loss_qualified"] is False)

        # ---- the S3 stop, in detail -----------------------------------
        s3 = SA.analyse_run(tmp / "S3_rep1")
        st = s3["stop"]
        cfg3 = A.condition("S3")
        ck("S3: the trip reason is UPSTREAM_STALE",
           st["trip_state"] == A.TRIP_UPSTREAM_STALE)
        ck("S3: the watchdog activation latency is recovered and lands in the "
           "contract window",
           st["watchdog_latency_within_window"] is True,
           f"{st['watchdog_activation_latency_s'] * 1e3:.2f} ms, window "
           f"{[round(x * 1e3, 1) for x in st['watchdog_latency_window_s']]} ms")
        ck("S3: the latency is at least the staleness timeout",
           st["watchdog_activation_latency_s"] >= cfg3.stale_timeout_s - 1e-9,
           f"T_stale = {cfg3.stale_timeout_s * 1e3:.0f} ms")
        ck("S3: exactly one stop message", st["stop_messages"] == 1)
        ck("S3: zero messages after the trip",
           st["messages_published_after_trip"] == 0)
        ck("S3: the stop was adopted", st["stop_adopted"] is True)
        ck("S3: the brake is attributed to the ACTIVE layer",
           st["attribution"].startswith("ACTIVE_WATCHDOG_BRAKING"),
           st["attribution"][:60])
        ck("S3: the passive brake tail was NOT entered",
           st["passive_tail_entered"] is False,
           "so the measured deceleration is the active stop's own brake")
        ck("S3: inequality I5's realised margin is positive and recorded",
           st["I5_realised_margin_s"] > 0,
           f"{st['I5_realised_margin_s'] * 1e3:.1f} ms")
        ck("S3: the commanded brake stays inside the budget",
           st["brake_commanded_within_budget"] is True,
           f"{st['brake_peak_commanded_decel_rad_s2']:.4f} of "
           f"{cfg3.a_stop_budget_rad_s2:.2f} rad/s^2")
        ck("S3: the stop displacement is recovered and inside the bound",
           st["stop_displacement_within_bound"] is True
           and st["stop_displacement_max_rad"] < 0.02,
           f"{st['stop_displacement_max_rad']:.5f} rad")
        ck("S3: settling is verified from joint-state feedback",
           st["settled"] is True)
        ck("S3: the stopping time from the trip is measured",
           st["stopping_time_from_trip_s"] > 0,
           f"{st['stopping_time_from_trip_s']:.3f} s")
        ck("S3: peak measured |q_dot| did not rise after the trip",
           st["peak_measured_vel_did_not_rise_after_trip"] is True)
        ck("S3: passive publisher-loss qualification is refused in the stop "
           "record too",
           st["passive_publisher_loss_qualified"] is False)
        ck("S0 does not trip", SA.analyse_run(tmp / "S0_rep1")["tripped"] is False)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ==========================================================================
# 7. Active versus passive, and the mutations each gate must catch
# ==========================================================================

def test_attribution_and_gate_mutations() -> None:
    head("7. Active vs passive attribution, and every gate's mutation test")
    tmp = Path(tempfile.mkdtemp(prefix="cs04stream_gate_"))
    try:
        # MIXED: plant a controller that had already entered the passive tail.
        synth_run(tmp / "mixed", "S3", 1, passive_tail_entered=True)
        mixed = SA.analyse_run(tmp / "mixed")
        ck("a controller already inside the passive tail is reported MIXED, "
           "not ACTIVE",
           str(mixed["brake_attribution"]).startswith("MIXED"),
           str(mixed["brake_attribution"])[:70])
        ck("the MIXED case records that the passive tail WAS entered",
           mixed["passive_tail_entered"] is True,
           "an active result must not stand in for a passive one")

        # A missing reset must be reported, never silently dropped.
        synth_run(tmp / "noreset", "S1", 1, break_reset_for_seq=5)
        nr = SA.analyse_run(tmp / "noreset")
        ck("a message with no adoption reset is reported and invalidates the "
           "run",
           nr["adoptions_without_reset"] >= 1 and not nr["usable"],
           f"{nr['adoptions_without_reset']} without reset")

        # The FIRST message is exempt, because contract section 6.3's gate is
        # messages - 1: that adoption replaces the home/idle trajectory, and
        # whether it produces a time_from_start DECREASE depends on something
        # this repository has not measured about an idle controller.
        synth_run(tmp / "nofirst", "S1", 1, break_reset_for_seq=0)
        nf = SA.analyse_run(tmp / "nofirst")
        ck("a missing reset on the FIRST message does NOT invalidate the run",
           nf["usable"], str(nf["invalid_reasons"][:2]))
        ck("the missing FIRST reset is RECORDED as an observation, not hidden",
           nf["first_message_reset_present"] is False
           and nf["adoptions_without_reset"] == 1
           and nf["adoptions_without_reset_excluding_first"] == 0,
           "the gate is messages - 1; a run is not failed on an unmeasured "
           "assumption about an idle controller")
        synth_run(tmp / "cleanfirst", "S1", 1)
        cf = SA.analyse_run(tmp / "cleanfirst")
        ck("a clean run records the FIRST reset as PRESENT",
           cf["first_message_reset_present"] is True and cf["usable"],
           "so True/False is a measurement about the controller, not a "
           "default")

        # Jitter beyond the gate must invalidate, and say it is fidelity.
        synth_run(tmp / "jitter", "S2", 1, planted_jitter_scale=40.0)
        jr = SA.analyse_run(tmp / "jitter")
        ck("jitter p99 beyond 0.5*t_pub invalidates the run",
           not jr["usable"]
           and any("jitter p99" in s for s in jr["invalid_reasons"]),
           f"p99 {jr['jitter_p99_s'] * 1e3:.2f} ms vs gate "
           f"{jr['jitter_tolerance_s'] * 1e3:.2f} ms")
        ck("the jitter reason states it is a TIMING-FIDELITY gate, not safety",
           any("TIMING-FIDELITY" in s for s in jr["invalid_reasons"]))

        # ---- a complete clean campaign ------------------------------------
        runs = []
        for rep in (1, 2, 3):
            for name in A.CONDITIONS:
                synth_run(tmp / f"{name}_rep{rep}", name, rep)
                runs.append(SA.analyse_run(tmp / f"{name}_rep{rep}"))
        by_cond = {n: SA.aggregate_condition([r for r in runs
                                              if r["condition"] == n])
                   for n in A.CONDITIONS}
        ck("all 12 synthetic runs are valid",
           all(r["usable"] for r in runs),
           f"{sum(1 for r in runs if r['usable'])}/12")
        for n in A.CONDITIONS:
            ck(f"{n}: three valid repetitions aggregate",
               by_cond[n]["valid_runs"] == 3
               and by_cond[n]["meets_rep_requirement"])

        manifest = dict(preflight_passed=True, teardown_clean=True,
                        evidence_dir=str(tmp), git_head="deadbeef",
                        contract="docs/chunk_safety/CS04_STREAMING_CONTRACT.md")
        acc = SA.acceptance(by_cond, runs, manifest)
        ck("a clean campaign does NOT self-report PASS: gate 10 is DEFERRED",
           acc["verdict"] == "INCOMPLETE",
           f"{acc['verdict']}: {acc['n_pass']} pass, {acc['n_fail']} fail, "
           f"{acc['n_undecided']} undecided")
        ck("the regression gate is explicitly DEFERRED, not asserted",
           next(g for g in acc["gates"] if g["gate"] == 10)["result"]
           == "DEFERRED")
        ck("no gate reads FAIL on clean evidence", acc["n_fail"] == 0)
        ck("gates 1-4, 7, 8 and 11 all PASS on clean evidence",
           all(next(g for g in acc["gates"] if g["gate"] == i)["result"]
               == "PASS" for i in (1, 2, 3, 4, 7, 8, 11)),
           str({g["gate"]: g["result"] for g in acc["gates"]}))
        ck("acceptance refuses the passive publisher-loss claim",
           acc["passive_publisher_loss_qualified"] is False)

        def verdict_of(gate_n: int, mutate) -> str:
            bc = {k: dict(v) for k, v in by_cond.items()}
            rs = [dict(r) for r in runs]
            mutate(bc, rs)
            a = SA.acceptance(bc, rs, manifest)
            return next(g for g in a["gates"]
                        if g["gate"] == gate_n)["result"]

        def drop_s2(bc, rs):
            bc.pop("S2")
            rs[:] = [r for r in rs if r["condition"] != "S2"]
        ck("gate 1 FAILS when a condition is missing",
           verdict_of(1, drop_s2) == "FAIL")

        def one_rep(bc, rs):
            bc["S1"]["meets_rep_requirement"] = False
        ck("gate 2 FAILS when a condition is short of valid repetitions",
           verdict_of(2, one_rep) == "FAIL")

        def lose_seam(bc, rs):
            bc["S1"]["seams_missing"] = 3
        ck("gate 3 FAILS when a seam carries no reset",
           verdict_of(3, lose_seam) == "FAIL")

        def wire_mismatch(bc, rs):
            for r in rs:
                if r["condition"] == "S1":
                    r["messages_seen_on_wire"] = r["messages_published"] - 1
                    break
        ck("gate 3 FAILS when a message never reaches the wire",
           verdict_of(3, wire_mismatch) == "FAIL")

        # ---- the adoption-latency acceptance rule ------------------------
        # The predicate this replaced could not fail: it accepted whenever a
        # max latency had been recorded at all. Every mutation below must move
        # gate 3, or the replacement is no better than what it replaced.
        def lat_unattributed(bc, rs):
            bc["S1"]["adoption_latency_accepted"] = False
            bc["S1"]["adoption_latency_unattributed_count"] = 1
        ck("gate 3 FAILS on an UNATTRIBUTED adoption-latency outlier",
           verdict_of(3, lat_unattributed) == "FAIL")

        def lat_ceiling(bc, rs):
            bc["S2"]["adoption_latency_accepted"] = False
            bc["S2"]["adoption_latency_over_ceiling_count"] = 1
        ck("gate 3 FAILS on a latency above the selected ceiling",
           verdict_of(3, lat_ceiling) == "FAIL")

        def lat_recorded_but_bad(bc, rs):
            # The EXACT shape the old predicate let through: outliers present
            # AND a max recorded. It must now FAIL.
            bc["S1"]["adoption_latency_outlier_count"] = 7
            bc["S1"]["adoption_latency_max_s"] = 0.030
            bc["S1"]["adoption_latency_unattributed_count"] = 7
            bc["S1"]["adoption_latency_accepted"] = False
        ck("gate 3 FAILS on outliers WITH a recorded max -- the exact input "
           "the superseded vacuous predicate accepted",
           verdict_of(3, lat_recorded_but_bad) == "FAIL")

        def lat_no_data(bc, rs):
            bc["S1"]["adoption_latency_accepted"] = None
        ck("gate 3 FAILS when the latency rule reached no decision: absence "
           "of data is not acceptance",
           verdict_of(3, lat_no_data) == "FAIL")

        def break_bounds(bc, rs):
            bc["S2"]["invariants_all_held"] = False
        ck("gate 4 FAILS when a commanded bound is breached",
           verdict_of(4, break_bounds) == "FAIL")

        def msg_after_trip(bc, rs):
            bc["S3"]["messages_published_after_trip_total"] = 1
        ck("gate 7 FAILS when a message follows the stop",
           verdict_of(7, msg_after_trip) == "FAIL")

        def not_settled(bc, rs):
            bc["S3"]["all_settled"] = False
        ck("gate 7 FAILS when settling is not verified",
           verdict_of(7, not_settled) == "FAIL")

        def late_trip(bc, rs):
            bc["S3"]["watchdog_latency_all_within_window"] = False
        ck("gate 7 FAILS when the watchdog trips outside its window",
           verdict_of(7, late_trip) == "FAIL")

        def far_stop(bc, rs):
            bc["S3"]["stop_displacement_max_rad"] = 0.05
        ck("gate 7 FAILS when the stop travels beyond 0.02 rad",
           verdict_of(7, far_stop) == "FAIL")

        def no_s0(bc, rs):
            bc["S0"]["valid"] = False
        ck("gate 8 FAILS without a valid S0 baseline",
           verdict_of(8, no_s0) == "FAIL")

        def no_preflight(bc, rs):
            pass
        bc2 = {k: dict(v) for k, v in by_cond.items()}
        a2 = SA.acceptance(bc2, runs, dict(manifest, preflight_passed=False))
        for gn in (5, 6, 9):
            ck(f"gate {gn} FAILS when preflight did not pass",
               next(g for g in a2["gates"] if g["gate"] == gn)["result"]
               == "FAIL")

        # ---- the rate-selection rule on MEASURED values ------------------
        rate_in = {n: dict(valid=by_cond[n].get("valid", False),
                           jitter_p99_s=by_cond[n].get("jitter_p99_s", 1e9),
                           max_seam_abs_acc_rad_s2=by_cond[n].get(
                               "max_seam_abs_acc_rad_s2", 1e9),
                           max_tracking_err_rad=by_cond[n].get(
                               "max_tracking_err_rad", 1e9))
                   for n in A.CONDITIONS}
        rate = A.select_streaming_rate(rate_in)
        ck("both rates are admissible on clean synthetic data",
           all(c["admissible"] for c in rate["candidates"]),
           str([(c["condition"], c["admissible"]) for c in rate["candidates"]]))
        ck("the rule selects the LOWEST admissible rate, which is S1 at 50 Hz",
           rate["selected"] == "S1",
           "every publication is a seam, so fewer is better at equal tracking")
        hobbled = dict(rate_in)
        hobbled["S1"] = dict(rate_in["S1"], jitter_p99_s=1.0)
        ck("S2 is selected when S1 is the inadmissible one",
           A.select_streaming_rate(hobbled)["selected"] == "S2")
        none_ok = {n: dict(v, jitter_p99_s=1.0) for n, v in rate_in.items()}
        ck("NO SELECTION is returned rather than a relaxed threshold",
           A.select_streaming_rate(none_ok)["selected"] is None)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ==========================================================================
# 8. The campaign's own plan arithmetic
# ==========================================================================

def test_adoption_latency_rule() -> None:
    """The rule on chosen (latency, gap) pairs -- not through a campaign.

    CS0.4 review item 4 asks whether a latency above 4 ms has an OBJECTIVE,
    PREDEFINED acceptance rule. These checks are what makes the answer
    verifiable: each pair is a decision the rule must make the same way every
    time, including the pairs it must REJECT.
    """
    head("test_adoption_latency_rule -- 4 ms outliers are decided by rule")
    cp = C.CONTROL_PERIOD_S
    cl = SA.classify_adoption_latency

    ck("the bound is 2 control periods = 4 ms, the resolution floor of this "
       "telemetry", near(SA.ADOPTION_LATENCY_BOUND_S, 0.004),
       f"{SA.ADOPTION_LATENCY_BOUND_S}")
    ck("the ceiling is a SELECTED 5 control periods = 10 ms, half of S1's "
       "20 ms publication interval", near(SA.ADOPTION_LATENCY_CEILING_S, 0.010),
       f"{SA.ADOPTION_LATENCY_CEILING_S}")
    ck("the ceiling is strictly above the bound, so there is a band in which "
       "attribution can actually decide the outcome",
       SA.ADOPTION_LATENCY_CEILING_S > SA.ADOPTION_LATENCY_BOUND_S)

    # -- at or below the bound: accepted, attribution irrelevant
    r = cl(0.002, cp)
    ck("a 2 ms latency is not an outlier at all",
       not r["over_bound"] and r["accepted"])
    r = cl(0.004, cp)
    ck("exactly 4 ms is NOT an outlier: the comparison is strict, so the "
       "resolution floor itself passes",
       not r["over_bound"] and r["accepted"])

    # -- above the bound, gap too small: UNATTRIBUTED, rejected
    r = cl(0.006, 0.002)
    ck("6 ms with a nominal 2 ms sample gap is UNATTRIBUTED and REJECTED: "
       "the samples were there and the adoption was still late",
       r["over_bound"] and not r["attributed_to_sampling"]
       and r["unattributed"] and not r["accepted"])

    # -- above the bound, gap accounts for it: ATTRIBUTED, accepted
    r = cl(0.006, 0.004)
    ck("6 ms with a MEASURED 4 ms sample gap is ATTRIBUTED to sampling and "
       "accepted: 6 - 2 <= 4, so the telemetry, not the controller, is what "
       "was late",
       r["over_bound"] and r["attributed_to_sampling"]
       and not r["unattributed"] and r["accepted"])

    # -- the boundary of attribution is exact, in both directions
    r = cl(0.006, 0.004 - 1e-6)
    ck("one microsecond less gap and the SAME latency is rejected: the "
       "attribution boundary is arithmetic, not judgement",
       r["unattributed"] and not r["accepted"])

    # -- the ceiling cannot be lifted by attribution
    r = cl(0.012, 0.050)
    ck("a 12 ms latency is REJECTED even when a 50 ms sample gap fully "
       "attributes it: a ceiling attribution can lift is not a ceiling",
       r["attributed_to_sampling"] and not r["unattributed"]
       and r["over_ceiling"] and not r["accepted"])
    r = cl(0.010, 0.050)
    ck("exactly at the 10 ms ceiling is still accepted when attributed; the "
       "ceiling comparison is strict too",
       not r["over_ceiling"] and r["accepted"])

    # -- the quantity the rule actually tests, reported for the evidence
    r = cl(0.0061, 0.0020)
    ck("the rule reports the IMPLIED CONTROLLER DELAY it tested -- latency "
       "minus the measured sample gap, which is how long after publication "
       "the last no-reset sample was taken",
       near(r["implied_controller_delay_s"], 0.0041)
       and near(r["controller_delay_allowance_s"], cp),
       f"{r['implied_controller_delay_s'] * 1e3:.2f} ms vs {cp * 1e3:.2f} ms "
       f"allowance")
    r = cl(0.003, 0.010)
    ck("the implied delay is clamped at zero: a sample gap wider than the "
       "latency implies no controller delay at all, not a negative one",
       r["implied_controller_delay_s"] == 0.0)
    ck("attribution is exactly 'implied delay <= one control period', so the "
       "rule rejects precisely when the controller, not the telemetry, was "
       "late",
       all((cl(l, g)["unattributed"] is True)
           == (l > SA.ADOPTION_LATENCY_BOUND_S
               and cl(l, g)["implied_controller_delay_s"] > cp + 1e-12)
           for l in (0.003, 0.005, 0.006, 0.009)
           for g in (0.001, 0.002, 0.004, 0.008)))

    # -- the rule is a function of its two arguments and nothing else
    ck("the rule is deterministic and stateless: the same pair decides the "
       "same way twice", cl(0.006, 0.002) == cl(0.006, 0.002))


def test_velocity_abort_covers_both_arms() -> None:
    """CS0.4 review item 2: the 0.5 rad/s primary abort on BOTH readings."""
    head("test_velocity_abort_covers_both_arms -- reference AND measured")
    ck("the primary abort on MEASURED joint velocity is 0.5 rad/s",
       near(A.ABORT_MEAS_VEL_PRIMARY_RAD_S, 0.5))
    ck("the primary abort on the CONTROLLER REFERENCE velocity exists as its "
       "own named constant", hasattr(A, "ABORT_REF_VEL_PRIMARY_RAD_S"))
    ck("...and is the SAME 0.5 rad/s bound: one threshold, two independent "
       "readings of the same physical quantity",
       near(A.ABORT_REF_VEL_PRIMARY_RAD_S, A.ABORT_MEAS_VEL_PRIMARY_RAD_S))
    ck("the 2.0 rad/s inherited backstop is unchanged and still above the "
       "primary", near(A.ABORT_MEAS_VEL_BACKSTOP_RAD_S, 2.0)
       and A.ABORT_MEAS_VEL_PRIMARY_RAD_S < A.ABORT_MEAS_VEL_BACKSTOP_RAD_S)

    for name in A.CONDITIONS:
        cfg = A.BY_NAME[name]
        ck(f"{name}: both abort arms are configured at 0.5 rad/s",
           near(cfg.abort_meas_vel_rad_s, 0.5)
           and near(cfg.abort_ref_vel_rad_s, 0.5))

    g = A.contract_snapshot(A.BY_NAME["S1"])["guards"]
    ck("the contract snapshot records BOTH arms by name, so the evidence says which "
       "signals were watched",
       g.get("abort_ref_vel_rad_s") == 0.5
       and "controller reference.velocities" in (g.get("abort_vel_arms") or [])
       and "measured joint_states.velocity" in (g.get("abort_vel_arms") or []))

    # The live runner must actually READ the reference velocity. Checked
    # against the source, because importing it needs rclpy.
    src = (Path(__file__).resolve().parent
           / "cs04_stream_run_condition.py").read_text()
    ck("the live abort loop reads reference_pos_vel() -- the reference arm is "
       "evaluated at run time, not only declared in the manifest",
       "node.reference_pos_vel()" in src
       and "cond.abort_ref_vel_rad_s" in src)
    ck("an unreadable reference is COUNTED, never silently treated as zero",
       "ref_vel_unavailable_samples += 1" in src)


def test_campaign_plan() -> None:
    head("8. The campaign plan and its message counts")
    ck("the campaign defaults to the full primary matrix",
       set(A.CONDITIONS) == {"S0", "S1", "S2", "S3"})
    ck("3 valid repetitions required, at most 4 attempts",
       A.VALID_REPS_REQUIRED == 3 and A.MAX_ATTEMPTS_PER_CONDITION == 4,
       f"{A.VALID_REPS_REQUIRED} / {A.MAX_ATTEMPTS_PER_CONDITION}")
    ck("the planned campaign is 12 runs",
       len(A.CONDITIONS) * A.VALID_REPS_REQUIRED == 12)

    # The contract's stated message counts, confirmed against the real adapter.
    for name, want in (("S0", 1), ("S1", 501), ("S2", 1001)):
        ad, _ = drive(A.condition(name))
        got = len(ad.published)
        ck(f"{name}: the adapter publishes {want} message(s) over the motion",
           got == want, f"{got}")
    ad3, _ = drive(A.condition("S3"), stop_after=A.S3_UPSTREAM_STOPS_AT_S)
    n_track = sum(1 for m in ad3.published if m.kind == A.KIND_TRACK)
    ck("S3: ~269 TRACK messages plus exactly 1 stop",
       260 <= n_track <= 275
       and sum(1 for m in ad3.published if m.kind == A.KIND_STOP) == 1,
       f"{n_track} track + 1 stop")

    # Runtime budget: the reason the single-launch form is the default.
    per_run_s = C.MOTION_T_S + C.RUN_TRAILING_S
    ck("12 runs of motion is well inside the ~30-40 min degradation window",
       12 * per_run_s < 30 * 60,
       f"{12 * per_run_s:.0f} s of motion, plus homing, preflight and teardown")


def main() -> int:
    print(__doc__.strip().splitlines()[0])
    print("=" * 74)
    test_wrappers_exist_and_reuse()
    test_nonfinite_refusal()
    test_invariants_offline()
    test_bracketing_vs_cs03_window()
    test_quantile()
    test_analysis_recovers_known_answers()
    test_attribution_and_gate_mutations()
    test_adoption_latency_rule()
    test_velocity_abort_covers_both_arms()
    test_campaign_plan()

    print()
    print(f"{CHECKS} checks, {len(FAILURES)} failure(s)")
    if FAILURES:
        for f in FAILURES:
            print(f"  FAILED: {f}")
        return 1
    print()
    print("The three runtime wrappers behave as the contract specifies, and")
    print("the analysis recovers an answer that was known by construction.")
    print("This says NOTHING about how the controller responds to a rolling")
    print("stream: the synthetic evidence was generated from the same model")
    print("the analyser was tested against, so the model cannot be falsified")
    print("by it. Only a LIVE campaign can establish that, and if a live")
    print("result disagrees with anything here, THE LIVE RESULT WINS.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
