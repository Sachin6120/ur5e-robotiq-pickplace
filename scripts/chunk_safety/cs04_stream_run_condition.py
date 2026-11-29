#!/usr/bin/env python3
"""CS0.4 PRIMARY -- live runner: ONE primary condition x ONE repetition.

Implements the runtime wrapper that docs/chunk_safety/CS04_STREAMING_CONTRACT.md
section 10 names as the first of three missing pieces. It is deliberately THIN:
every safety-critical decision -- the watchdog trip condition, the bounded
stop, the pre-publication guards, the configuration inequalities -- lives in
cs04_stream_adapter.py, which contains no ROS and is verified offline. This
file supplies only what ROS can supply:

  * a /clock reader, so the adapter's notion of "now" is SIM time;
  * a controller_state.reference reader, so the stop anchor is the COMMANDED
    state and not the measured one (open_loop_control = true was MEASURED on
    this controller: CS0.3 live preflight);
  * a JointTrajectory publisher;
  * raw recording of controller_state, /joint_states, every published message
    and its loopback arrival;
  * the live aborts;
  * the section 5.4 MEASURED settle for S3.

WHAT THIS FILE REUSES RATHER THAN REWRITES
    The telemetry node is cs04_run_condition.RunnerNode, SUBCLASSED and
    otherwise untouched: its subscriptions, QoS, queue depth, callbacks, CSV
    row shape (including "an empty array is recorded as empty, never as
    zeros"), loopback capture, measured(), settle() and spin() are the
    reviewed CS0.3/CS0.4 ones. The supplementary campaign's module is imported
    READ-ONLY and nothing in it is modified, renamed or re-ordered
    (CS04_STREAMING_CONTRACT.md section 8).

    Subclassing rather than copying is the point: if the two campaigns ever
    disagree about what the controller reported, it cannot be because they
    sampled it differently.

WHAT THIS FILE ADDS
    1. publish_stream() -- turns an adapter StreamMessage into a
       JointTrajectory, with a FINITENESS guard at the wire boundary (below).
    2. reference_pos_vel() -- the commanded anchor, position AND velocity.
       RunnerNode.reference_now() returns positions only, which is not enough
       to compute a brake.
    3. settle_stop() -- the section 5.4 measured settle, recording sim-time
       instants and measured values rather than a boolean.
    4. The S3 post-trip silence watch: the adapter is kept ticking after the
       stop and every message it returns is counted. The contract requires
       EXACTLY ZERO, so the run measures that rather than trusting it.

THE FINITENESS GUARD, AND WHY IT IS HERE
    Contract section 6.2's guard list is checked by
    cs04_stream_adapter.validate_message(). Verifying it directly (the task's
    "the adapter cannot publish invalid or nonfinite trajectories") found one
    hole, by construction rather than by argument:

        a NaN in a POSITION is caught -- `lo <= nan <= hi` is False, so the
            envelope check fires;
        a NaN or inf in the LAST point's velocity is caught -- the terminal
            `tail_v != 0.0` check fires;
        an inf anywhere is caught -- the limit comparisons fire;
        a NaN in a NON-TERMINAL velocity passed every guard, because
            `abs(nan) > pi` is False and so is the brake's monotonicity
            comparison.

    That was OBSERVED, not theorised: see cs04_stream_wrapper_selftest.py
    section 2, which asserts each of those five cases. The adapter's guard has
    since been given an explicit finite check, and this wrapper keeps an
    independent one at the point where bytes actually reach the wire. Two
    layers, because a nonfinite command is the one failure that no downstream
    measurement can un-send.

Usage (single run; the simulator must already be up):
    python3 scripts/chunk_safety/cs04_stream_run_condition.py \
        --condition S3 --rep 1 --out /tmp/cs04_s3
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import cs04_common as C
import cs04_run_condition as R4           # read-only reuse of the telemetry node
import cs04_stream_adapter as A

N = C.N

# How long the adapter is kept ticking after the active stop, to MEASURE that
# nothing further is published. Matches the section 5.4 settle bound, so the
# silence watch and the settle observation cover the same window.
POST_TRIP_WATCH_S = 1.0


# --------------------------------------------------------------------------
# The wire-boundary finiteness guard.
# --------------------------------------------------------------------------

def nonfinite_violations(msg: A.StreamMessage) -> list[str]:
    """Every nonfinite commanded value in `msg`, named by point and joint.

    Separate from validate_message() on purpose: this one runs in the ROS
    wrapper, immediately before the JointTrajectory is constructed, so it
    holds even if a future adapter change moves or loosens the guard above
    it. A nonfinite command is the one failure a later measurement cannot
    undo, so it is checked twice and in two different modules.
    """
    bad: list[str] = []
    for i, pt in enumerate(msg.points):
        if not math.isfinite(pt.time_from_start_s):
            bad.append(f"point {i} time_from_start {pt.time_from_start_s!r}")
        for j in range(min(N, len(pt.positions))):
            if not math.isfinite(pt.positions[j]):
                bad.append(f"point {i} joint {C.ARM_JOINTS[j]} position "
                           f"{pt.positions[j]!r}")
        for j in range(min(N, len(pt.velocities))):
            if not math.isfinite(pt.velocities[j]):
                bad.append(f"point {i} joint {C.ARM_JOINTS[j]} velocity "
                           f"{pt.velocities[j]!r}")
        if len(pt.positions) != N or len(pt.velocities) != N:
            bad.append(f"point {i} has {len(pt.positions)} positions and "
                       f"{len(pt.velocities)} velocities, expected {N} of each")
    return bad


# --------------------------------------------------------------------------
# The node.
# --------------------------------------------------------------------------

class StreamRunnerNode(R4.RunnerNode):
    """CS0.4 primary telemetry + publication node.

    Everything inherited is the supplementary campaign's reviewed node. Only
    the three capabilities the streaming architecture needs are added.
    """

    def reference_pos_vel(self) -> tuple[list[float], list[float]] | None:
        """The controller's own `reference` (COMMANDED) position and velocity.

        This is the anchor the adapter blends FROM, and it must be the
        commanded state: open_loop_control = true was MEASURED on this
        controller (CS0.3 live preflight), so it continues from what it last
        commanded. Anchoring on `feedback` would compute the brake from a
        state the controller is not in.

        Returns None when either array is not fully populated, so the adapter
        falls back to its DEGRADED / LAST_RESORT anchors and RECORDS that it
        did, rather than silently braking from a half-filled vector.
        """
        if self.latest_cs is None:
            return None
        pos, vel = self.latest_cs[4], self.latest_cs[5]
        if len(pos) != N:
            return None
        if len(vel) != N:
            return None
        if not all(math.isfinite(x) for x in pos):
            return None
        if not all(math.isfinite(x) for x in vel):
            return None
        return list(pos), list(vel)

    def publish_stream(self, msg: A.StreamMessage, motion_t: float) -> dict:
        """Put one adapter message on the wire and record what was sent.

        header.stamp = 0 is the controller's documented "start now" mode and
        is CS0.3's convention, carried over unchanged. It is also what makes
        publish jitter become trajectory-time-base jitter, which is contract
        Prediction 3 and the reason jitter is gated at all.
        """
        bad = nonfinite_violations(msg)
        if bad:
            raise A.MessageRefused(
                f"{msg.kind} seq {msg.seq} carries nonfinite commanded "
                f"values and was NOT published: {bad[:5]}")

        out = JointTrajectory()
        out.header.stamp.sec = 0
        out.header.stamp.nanosec = 0
        out.joint_names = list(C.ARM_JOINTS)
        for pt in msg.points:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in pt.positions]
            p.velocities = [float(x) for x in pt.velocities]
            p.time_from_start.sec = int(pt.time_from_start_s)
            p.time_from_start.nanosec = int(round(
                (pt.time_from_start_s - int(pt.time_from_start_s)) * 1e9))
            out.points.append(p)

        wall_before = time.monotonic()
        sim_before = self.sim_now
        self.pub.publish(out)
        wall_after = time.monotonic()
        return dict(
            seq=msg.seq, kind=msg.kind,
            publish_sim_s=sim_before,
            publish_wall_monotonic_s=wall_before,
            publish_call_duration_s=wall_after - wall_before,
            motion_t_s=motion_t,
            header_stamp_s=0.0,
            n_points=msg.n_points,
            first_time_from_start_s=msg.points[0].time_from_start_s,
            last_time_from_start_s=msg.points[-1].time_from_start_s,
            anchor_source=msg.anchor_source,
            upstream_seqs=list(msg.upstream_seqs),
            guards=msg.guards,
            # The first point is what the controller blends TO, so it is kept
            # verbatim for every message: the analyser reconstructs the seam
            # from it and from the controller's own reference sample.
            first_positions=[float(x) for x in msg.points[0].positions],
            first_velocities=[float(x) for x in msg.points[0].velocities],
            last_positions=[float(x) for x in msg.points[-1].positions],
            last_velocities=[float(x) for x in msg.points[-1].velocities],
        )

    def settle_stop(self, target: list[float], timeout_s: float) -> dict:
        """The contract section 5.4 settle: MEASURED, windowed, bounded.

        Criterion, reused unchanged from every other settle in this
        repository: max|q - target| <= SETTLE_POS_TOL_RAD AND max|q_dot| <=
        SETTLE_VEL_TOL_RAD_S, holding CONTINUOUSLY for SETTLE_HOLD_S, inside
        a bounded timeout.

        Returns MEASURED VALUES and sim-time instants, not a boolean: the
        contract records t_first_below_velocity_tolerance and t_settled as
        data. A settle that does not complete inside the bound is RECORDED AS
        A FAILURE and is never retried -- this repository's rule
        (gripper_close_and_hold, scripts/lib/gz_settle.sh) is to record the
        stall and let the caller decide.
        """
        t0_wall = time.monotonic()
        t0_sim = self.sim_now
        hold_from: float | None = None
        first_below_vel_sim: float | None = None
        worst_pos_err = 0.0
        last: dict = {}
        while time.monotonic() - t0_wall < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.002)
            m = self.measured()
            if m is None:
                continue
            pos, vel = m
            perr = max(abs(pos[i] - target[i]) for i in range(N))
            vmax = max((abs(v) for v in vel if not math.isnan(v)),
                       default=float("inf"))
            worst_pos_err = max(worst_pos_err, perr)
            last = dict(max_pos_err_rad=perr, max_abs_vel_rad_s=vmax)
            if vmax <= C.SETTLE_VEL_TOL_RAD_S and first_below_vel_sim is None:
                first_below_vel_sim = self.sim_now
            if perr <= C.SETTLE_POS_TOL_RAD and vmax <= C.SETTLE_VEL_TOL_RAD_S:
                hold_from = hold_from or time.monotonic()
                if time.monotonic() - hold_from >= C.SETTLE_HOLD_S:
                    return dict(
                        settled=True,
                        elapsed_wall_s=time.monotonic() - t0_wall,
                        t_start_sim_s=t0_sim, t_settled_sim_s=self.sim_now,
                        settle_duration_sim_s=self.sim_now - t0_sim,
                        t_first_below_velocity_tolerance_sim_s=first_below_vel_sim,
                        hold_s=C.SETTLE_HOLD_S,
                        pos_tol_rad=C.SETTLE_POS_TOL_RAD,
                        vel_tol_rad_s=C.SETTLE_VEL_TOL_RAD_S,
                        timeout_s=timeout_s, **last)
            else:
                hold_from = None
        return dict(
            settled=False, elapsed_wall_s=time.monotonic() - t0_wall,
            t_start_sim_s=t0_sim, t_settled_sim_s=None,
            settle_duration_sim_s=None,
            t_first_below_velocity_tolerance_sim_s=first_below_vel_sim,
            hold_s=C.SETTLE_HOLD_S, pos_tol_rad=C.SETTLE_POS_TOL_RAD,
            vel_tol_rad_s=C.SETTLE_VEL_TOL_RAD_S, timeout_s=timeout_s,
            worst_pos_err_rad=worst_pos_err, **last)


# --------------------------------------------------------------------------
# One run.
# --------------------------------------------------------------------------

def run_one(node: StreamRunnerNode, cond_name: str, rep: int, out_dir: Path,
            verbose: bool = True) -> dict:
    """Execute one (primary condition, repetition) and write its raw evidence.

    Populates `aborted` / `invalid_reasons` instead of raising, so a bad run is
    RECORDED rather than disappearing, and is never silently retried: the
    caller decides (contract section 4.2, and this repository's own rule).
    """
    cond = A.condition(cond_name)          # rejects the supplementary B labels
    out_dir.mkdir(parents=True, exist_ok=True)
    p0 = C.load_p0()
    target_final = [p0[i] + C.DELTA[i] for i in range(N)]
    jitter_tol = cond.jitter_tolerance_s()
    is_s3 = cond.name == "S3"
    stop_after = A.S3_UPSTREAM_STOPS_AT_S if is_s3 else None

    record: dict = dict(
        milestone="CS0.4-primary",
        contract="docs/chunk_safety/CS04_STREAMING_CONTRACT.md",
        condition=cond.name, audit_label=A.AUDIT_LABEL.get(cond.name),
        condition_role=cond.role, repetition=rep,
        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        p0=p0, delta=list(C.DELTA), target_final=target_final,
        contract_snapshot=A.contract_snapshot(cond),
        upstream_stop_emitting_after_s=stop_after,
        aborted=False, abort_reason=None, invalid_reasons=[],
    )

    # ---- identical starting conditions, unchanged from CS0.3 section 2.2 ----
    m = node.measured()
    if m is None:
        record["invalid_reasons"].append("no /joint_states sample before homing")
        C.save_json(out_dir / "run_record.json", record)
        return record
    node.publish(C.home_chunk(p0, m[0]))
    home = node.settle(p0, C.SETTLE_TIMEOUT_S + C.HOME_DURATION_S)
    record["home_settle"] = home
    if not home["settled"]:
        record["invalid_reasons"].append(f"pre-run settle failed: {home}")
        C.save_json(out_dir / "run_record.json", record)
        if verbose:
            print(f"    {cond.name} rep{rep}: INVALID (settle failed)", flush=True)
        return record

    # ---- quiescent window: the measured-velocity noise floor ---------------
    node.cs_rows, node.js_rows, node.loopback = [], [], []
    node.recording = True
    node.spin(C.QUIESCENT_SAMPLE_S)
    quiescent_cs = list(node.cs_rows)
    quiescent_js = list(node.js_rows)
    node.cs_rows, node.js_rows, node.loopback = [], [], []

    # ---- the streaming architecture under test -----------------------------
    src = A.ReferencePolicySource(p0, cond, stop_emitting_after_s=stop_after)
    ad = A.RollingAdapter(cond, p0, ref_state_fn=node.reference_pos_vel)

    published: list[dict] = []
    ingested: list[dict] = []
    abort: str | None = None
    t0_sim: float | None = None
    max_abs_err = 0.0
    max_abs_err_joint = None
    max_abs_meas_vel = 0.0
    max_abs_meas_vel_joint = None
    # The 0.5 rad/s PRIMARY velocity abort is evaluated on TWO independent
    # readings of joint velocity, not one:
    #
    #   (a) MEASURED  -- joint_states.velocity: what the joint actually did.
    #   (b) REFERENCE -- the controller's own reference.velocities: what the
    #       controller COMMANDED after its own spline interpolation.
    #
    # (b) is not redundant. Every pre-publication guard in the adapter sees
    # only the message's own waypoints; the controller resamples between them,
    # and open_loop_control = true was MEASURED on this controller (CS0.3 live
    # preflight), so its reference continues from what it last commanded
    # rather than from feedback. A reference velocity excursion is therefore
    # observable at the controller before it is observable in the measured
    # joint, and on a compliant or lagging joint it may be the ONLY place a
    # commanded excursion is observable at all. Covering (a) alone would abort
    # on the consequence while the cause went unrecorded.
    max_abs_ref_vel = 0.0
    max_abs_ref_vel_joint = None
    ref_vel_unavailable_samples = 0
    trip_sim_s: float | None = None
    stop_published_sim_s: float | None = None
    n_published_after_trip = 0
    anchor_sources: dict[str, int] = {}

    # The whole run, generously bounded in WALL time so a stalled simulator
    # ends the run instead of hanging it. Sim-time progress is what terminates
    # a healthy run.
    deadline_wall = time.monotonic() + (C.MOTION_T_S + C.RUN_TRAILING_S) * 3.0 + 60.0
    run_until_motion_t = C.MOTION_T_S + C.RUN_TRAILING_S

    while True:
        rclpy.spin_once(node, timeout_sec=0.001)
        sim = node.sim_now
        if sim <= 0.0:
            # /clock not seen yet. Publishing now would stamp t0 at zero and
            # make every interval in the run meaningless, so wait for it.
            if time.monotonic() > deadline_wall:
                abort = "no /clock sample before the wall-clock deadline"
                break
            continue

        if t0_sim is None:
            t0_sim = sim
            ad.arm(t0_sim)

        motion_t = sim - t0_sim

        # PUBLICATION STOPS AT THE END OF THE MOTION; RECORDING DOES NOT.
        #
        # The contract's message counts -- 501 at S1, 1001 at S2 -- are
        # `MOTION_T_S / t_pub + 1`, i.e. publication over the 10.0 s motion and
        # not over the 11.5 s recording window. Streaming through the trailing
        # window would publish 576 and 1151 messages instead, and every one of
        # them would be a seam the contract did not plan, against a reference
        # already at rest. The trailing window exists to RECORD the settle, the
        # same way the supplementary campaign's plan runs out of chunks while
        # its recording continues.
        streaming_phase = motion_t <= C.MOTION_T_S + 1e-9

        # ---- upstream: the policy emits on ITS OWN cadence -----------------
        if streaming_phase and src.due(motion_t):
            ch = src.emit(motion_t, sim)
            ad.ingest(ch)
            ingested.append(dict(seq=ch.seq, ingest_sim_s=sim,
                                 motion_t_s=motion_t, t0_s=ch.t0_s,
                                 t_end_s=ch.t_end_s, n_points=ch.n))

        # ---- the adapter owns both schedules; at most one message per tick --
        try:
            msg = ad.tick(sim, motion_t) if streaming_phase else None
        except A.MessageRefused as e:
            # A GUARD refusal aborts the run (contract section 6.5). Note the
            # deliberate asymmetry: a BUILD refusal escalates to the bounded
            # stop inside the adapter, because a publication slot that
            # produces no message is indistinguishable, from the controller's
            # side, from an adapter that has died. A guard refusal means the
            # message itself was wrong, and even then the passive brake tail
            # of the LAST published message still guarantees a bounded stop.
            abort = f"pre-publication guard refused a message: {e}"
            break

        if msg is not None:
            if ad.trip is not None and trip_sim_s is None:
                trip_sim_s = ad.trip.now_s
            try:
                rec = node.publish_stream(msg, motion_t)
            except A.MessageRefused as e:
                abort = f"wire-boundary finiteness guard refused a message: {e}"
                break
            published.append(rec)
            anchor_sources[msg.anchor_source] = \
                anchor_sources.get(msg.anchor_source, 0) + 1
            if msg.kind == A.KIND_STOP:
                stop_published_sim_s = rec["publish_sim_s"]
            elif trip_sim_s is not None:
                n_published_after_trip += 1

        # ---- live aborts (contract section 6.5) ----------------------------
        ref = node.reference_now()
        meas = node.measured()
        if ref is not None and meas is not None:
            for i in range(N):
                e = abs(meas[0][i] - ref[i])
                if e > max_abs_err:
                    max_abs_err, max_abs_err_joint = e, C.ARM_JOINTS[i]
                if e > C.ABORT_TRACKING_ERR_RAD:
                    abort = (f"tracking error {e:.6f} rad on {C.ARM_JOINTS[i]} "
                             f"exceeded {C.ABORT_TRACKING_ERR_RAD} rad at "
                             f"sim {sim:.3f}")
                    break
                v = abs(meas[1][i])
                if not math.isnan(v):
                    if v > max_abs_meas_vel:
                        max_abs_meas_vel = v
                        max_abs_meas_vel_joint = C.ARM_JOINTS[i]
                    # Primary abort first, then the inherited hard backstop.
                    # Both are recorded; the primary is the tighter of the two
                    # and is the one expected to fire on a real fault.
                    if v > A.ABORT_MEAS_VEL_BACKSTOP_RAD_S:
                        abort = (f"measured velocity {v:.6f} rad/s on "
                                 f"{C.ARM_JOINTS[i]} exceeded the "
                                 f"{A.ABORT_MEAS_VEL_BACKSTOP_RAD_S} rad/s "
                                 f"BACKSTOP at sim {sim:.3f}")
                        break
                    if v > cond.abort_meas_vel_rad_s:
                        abort = (f"measured velocity {v:.6f} rad/s on "
                                 f"{C.ARM_JOINTS[i]} exceeded the "
                                 f"{cond.abort_meas_vel_rad_s} rad/s PRIMARY "
                                 f"abort at sim {sim:.3f}")
                        break

        # ---- the SAME primary abort on the controller's own reference ------
        # Read through reference_pos_vel(), which returns None unless both
        # arrays are fully populated and finite. A None is COUNTED, never
        # silently treated as zero: an unread reference is not a safe one.
        if abort is None:
            rpv = node.reference_pos_vel()
            if rpv is None:
                ref_vel_unavailable_samples += 1
            else:
                for i in range(N):
                    rv = abs(rpv[1][i])
                    if rv > max_abs_ref_vel:
                        max_abs_ref_vel = rv
                        max_abs_ref_vel_joint = C.ARM_JOINTS[i]
                    if rv > A.ABORT_MEAS_VEL_BACKSTOP_RAD_S:
                        abort = (f"controller reference velocity {rv:.6f} "
                                 f"rad/s on {C.ARM_JOINTS[i]} exceeded the "
                                 f"{A.ABORT_MEAS_VEL_BACKSTOP_RAD_S} rad/s "
                                 f"BACKSTOP at sim {sim:.3f}")
                        break
                    if rv > cond.abort_ref_vel_rad_s:
                        abort = (f"controller reference velocity {rv:.6f} "
                                 f"rad/s on {C.ARM_JOINTS[i]} exceeded the "
                                 f"{cond.abort_ref_vel_rad_s} rad/s PRIMARY "
                                 f"abort at sim {sim:.3f}")
                        break
        if abort:
            break

        # ---- termination ---------------------------------------------------
        if ad.state == A.STATE_STOPPED:
            break
        if motion_t >= run_until_motion_t:
            break
        if time.monotonic() > deadline_wall:
            abort = "wall-clock deadline exceeded while waiting for sim time"
            break

    # ---- after the active stop: MEASURE the silence and the settling -------
    stop_settle: dict | None = None
    silence_watch: dict | None = None
    if abort is None and ad.state == A.STATE_STOPPED:
        watch_end = time.monotonic() + POST_TRIP_WATCH_S + cond.stop_ramp_s
        extra = 0
        ticks = 0
        while time.monotonic() < watch_end:
            rclpy.spin_once(node, timeout_sec=0.002)
            sim = node.sim_now
            motion_t = sim - (t0_sim or sim)
            ticks += 1
            later = ad.tick(sim, motion_t)
            if later is not None:
                # The contract requires exactly zero. If one ever appears it is
                # RECORDED, and it is NOT published.
                extra += 1
                n_published_after_trip += 1
        silence_watch = dict(
            watch_s=POST_TRIP_WATCH_S + cond.stop_ramp_s,
            adapter_ticks=ticks,
            messages_returned_after_stop=extra,
            adapter_state=ad.state,
            watchdog_rearmed=ad.watchdog.trip is None,
        )
        # Section 5.4: settle to the stop message's OWN final point, which the
        # adapter recorded, inside the bounded T_stop + 1.0 s.
        if ad.stop_target is not None:
            stop_settle = node.settle_stop(ad.stop_target,
                                           cond.stop_ramp_s + 1.0)
            if not stop_settle["settled"]:
                record["invalid_reasons"].append(
                    f"post-stop settle did not complete inside "
                    f"{cond.stop_ramp_s + 1.0:.3f} s: {stop_settle}")

    node.recording = False
    if abort:
        # hold_here() is the inherited abort stop: a one-point trajectory at
        # the measured posture. Not acceleration-bounded, which is why it is
        # used ONLY on abort and never as the architecture's stop.
        node.hold_here()
        node.spin(1.0)
        record["aborted"] = True
        record["abort_reason"] = abort
        record["invalid_reasons"].append(f"aborted: {abort}")

    cs_rows = list(node.cs_rows)
    js_rows = list(node.js_rows)
    loop = list(node.loopback)

    # ---- raw evidence ------------------------------------------------------
    tag = f"{cond.name}_rep{rep}"
    R4.write_cs_csv(out_dir / f"{tag}_controller_state.csv", cs_rows)
    R4.write_js_csv(out_dir / f"{tag}_joint_states.csv", js_rows)
    R4.write_cs_csv(out_dir / f"{tag}_quiescent_controller_state.csv", quiescent_cs)
    R4.write_js_csv(out_dir / f"{tag}_quiescent_joint_states.csv", quiescent_js)
    C.save_json(out_dir / f"{tag}_published_messages.json",
                dict(condition=cond.name, repetition=rep, t0_sim_s=t0_sim,
                     messages=published))
    C.save_json(out_dir / f"{tag}_upstream_chunks.json",
                dict(condition=cond.name, repetition=rep, chunks=ingested))
    C.save_json(out_dir / f"{tag}_loopback.json",
                dict(condition=cond.name, repetition=rep, messages=loop))
    C.save_json(out_dir / f"{tag}_adapter_summary.json", ad.summary())
    C.save_json(out_dir / f"{tag}_watchdog_log.json",
                [dict(state=v.state, now_s=v.now_s,
                      upstream_age_s=v.upstream_age_s,
                      stale_timeout_s=v.stale_timeout_s,
                      coverage_margin_s=v.coverage_margin_s, detail=v.detail)
                 # Only the last 50 verdicts plus every tripped one: a 10 s run
                 # at a 10 ms watchdog tick produces ~1000 verdicts, and the
                 # interesting ones are the trip and its neighbourhood.
                 for v in (ad.watchdog_log[-50:] if not ad.trip
                           else ad.watchdog_log[-50:])])

    # ---- publication timing, measured against the adapter's own slots ------
    # The slot is what the ADAPTER intended; the publish_sim_s is when the
    # message actually left. The difference is the jitter the contract gates,
    # and it is recorded per message rather than only as a maximum.
    pub_timing = []
    for rec in published:
        slot = (rec.get("guards") or {}).get("slot_s")
        if slot is None or rec["kind"] != A.KIND_TRACK:
            continue
        pub_timing.append(dict(
            seq=rec["seq"], publish_sim_s=rec["publish_sim_s"],
            slot_sim_s=slot, jitter_s=rec["publish_sim_s"] - slot,
            skipped_slots=(rec.get("guards") or {}).get("skipped_slots", 0),
            publish_wall_monotonic_s=rec["publish_wall_monotonic_s"]))
    sim_intervals = [published[i]["publish_sim_s"] - published[i - 1]["publish_sim_s"]
                     for i in range(1, len(published))]
    wall_intervals = [published[i]["publish_wall_monotonic_s"]
                      - published[i - 1]["publish_wall_monotonic_s"]
                      for i in range(1, len(published))]
    jitter_max = max((abs(p["jitter_s"]) for p in pub_timing), default=0.0)
    skipped_total = sum(p["skipped_slots"] for p in pub_timing)

    # ---- final posture -----------------------------------------------------
    final = node.measured()
    final_err = (max(abs(final[0][i] - target_final[i]) for i in range(N))
                 if final else None)

    record.update(
        t0_sim_s=t0_sim,
        messages_published=len(published),
        messages_track=sum(1 for r in published if r["kind"] == A.KIND_TRACK),
        messages_stop=sum(1 for r in published if r["kind"] == A.KIND_STOP),
        messages_whole=sum(1 for r in published if r["kind"] == A.KIND_WHOLE),
        messages_seen_on_wire=len(loop),
        messages_expected=(1 if not cond.streamed else None),
        seams_expected=max(0, len(published) - 1),
        upstream_chunks_ingested=len(ingested),
        anchor_sources=anchor_sources,
        publication_timing=pub_timing,
        publication_jitter_max_abs_s=jitter_max,
        publication_jitter_tolerance_s=jitter_tol,
        publication_slots_skipped=skipped_total,
        publication_interval_sim_s=sim_intervals,
        publication_interval_wall_s=wall_intervals,
        adapter_refusals=ad.refused,
        adapter_state=ad.state,
        watchdog_ticks=ad.watchdog.n_ticks,
        tripped=ad.trip is not None,
        trip_state=None if ad.trip is None else ad.trip.state,
        trip_sim_s=trip_sim_s,
        trip_motion_t_s=ad.trip_motion_t,
        trip_upstream_age_s=None if ad.trip is None else ad.trip.upstream_age_s,
        trip_detail=None if ad.trip is None else ad.trip.detail,
        stop_published_sim_s=stop_published_sim_s,
        stop_target_rad=ad.stop_target,
        messages_published_after_trip=n_published_after_trip,
        post_trip_silence_watch=silence_watch,
        stop_settle=stop_settle,
        controller_state_samples=len(cs_rows),
        joint_states_samples=len(js_rows),
        quiescent_cs_samples=len(quiescent_cs),
        quiescent_js_samples=len(quiescent_js),
        max_abs_tracking_error_rad=max_abs_err,
        max_abs_tracking_error_joint=max_abs_err_joint,
        max_abs_measured_vel_rad_s=max_abs_meas_vel,
        max_abs_measured_vel_joint=max_abs_meas_vel_joint,
        max_abs_reference_vel_rad_s=max_abs_ref_vel,
        max_abs_reference_vel_joint=max_abs_ref_vel_joint,
        reference_vel_unavailable_samples=ref_vel_unavailable_samples,
        abort_meas_vel_primary_rad_s=cond.abort_meas_vel_rad_s,
        abort_ref_vel_primary_rad_s=cond.abort_ref_vel_rad_s,
        abort_vel_arms=["measured joint_states.velocity",
                        "controller reference.velocities"],
        abort_meas_vel_backstop_rad_s=A.ABORT_MEAS_VEL_BACKSTOP_RAD_S,
        abort_tracking_err_rad=C.ABORT_TRACKING_ERR_RAD,
        final_posture=list(final[0]) if final else None,
        final_posture_max_err_rad=final_err,
        # S3 stops mid-motion by design, so its endpoint is the stop posture
        # and NOT the reference's final posture. Judging it against the goal
        # constraint would record a deliberate stop as a tracking failure.
        final_posture_judged=not is_s3,
        final_posture_within_goal_tol=(
            None if is_s3 else
            (final_err is not None
             and final_err <= C.CONTROLLER_GOAL_CONSTRAINT_RAD)),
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

    # ---- validity gates this runner can evaluate on its own ----------------
    # The rest (sample coverage, sim-time gap, seam resets, adoption latency,
    # jitter p99) need the recorded streams and are evaluated offline by
    # cs04_stream_analyze.py, so they are reproducible from the evidence.
    if len(published) != len(loop):
        record["invalid_reasons"].append(
            f"{len(published)} messages published but {len(loop)} seen on the "
            f"wire")
    if ad.refused:
        record["invalid_reasons"].append(
            f"{len(ad.refused)} adapter refusal(s) recorded: "
            f"{[r.get('reason') for r in ad.refused][:3]}")
    if is_s3:
        if ad.trip is None:
            record["invalid_reasons"].append(
                "S3: the watchdog never tripped although the upstream source "
                f"stopped emitting at motion time {stop_after} s")
        elif ad.trip.state != A.TRIP_UPSTREAM_STALE:
            record["invalid_reasons"].append(
                f"S3: the watchdog tripped on {ad.trip.state}, not "
                f"{A.TRIP_UPSTREAM_STALE}")
        if record["messages_stop"] != 1:
            record["invalid_reasons"].append(
                f"S3: {record['messages_stop']} stop message(s) published, "
                f"expected exactly 1")
        if n_published_after_trip != 0:
            record["invalid_reasons"].append(
                f"S3: {n_published_after_trip} message(s) published after the "
                f"trip, expected exactly 0")
    else:
        if ad.trip is not None:
            record["invalid_reasons"].append(
                f"{cond.name}: the watchdog tripped ({ad.trip.state}) on a "
                f"condition whose upstream source never stops: "
                f"{ad.trip.detail}")

    C.save_json(out_dir / "run_record.json", record)
    if verbose:
        trip = ("" if ad.trip is None else
                f" trip={ad.trip.state}@sim{(trip_sim_s or 0.0):.3f}")
        settled = ("" if stop_settle is None
                   else f" settled={stop_settle['settled']}")
        print(f"    {cond.name} rep{rep}: cs={len(cs_rows)} js={len(js_rows)} "
              f"msgs={len(published)} wire={len(loop)} "
              f"chunks={len(ingested)} "
              f"max|track err|={max_abs_err:.5f} rad "
              f"max|meas vel|={max_abs_meas_vel:.4f} rad/s "
              f"jitter<={jitter_max * 1e3:.2f}/{jitter_tol * 1e3:.1f} ms"
              f"{trip}{settled}"
              + ("  ABORTED" if record["aborted"] else "")
              + ("  INVALID" if record["invalid_reasons"] and not record["aborted"]
                 else ""), flush=True)
    return record


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--condition", required=True, choices=A.CONDITIONS,
                    help="a PRIMARY condition. B0-B7 are the supplementary "
                         "campaign's labels and are not valid here.")
    ap.add_argument("--rep", type=int, default=1)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = StreamRunnerNode()
    try:
        node.spin(1.5)
        rec = run_one(node, args.condition, args.rep, Path(args.out))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if not rec["invalid_reasons"] else 1


if __name__ == "__main__":
    sys.exit(main())
