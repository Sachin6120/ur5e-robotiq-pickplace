#!/usr/bin/env python3
"""CS0.3 runner: execute one condition x one repetition and record raw data.

Implements exactly what docs/chunk_safety/CS03_EXPERIMENT_CONTRACT.md froze.
Characterization only: the sole thing published is
trajectory_msgs/JointTrajectory on /arm_controller/joint_trajectory. No
smoothing, no filtering, no conditioning of any kind is applied to the
commanded data, and no production file is touched.

Captured per run:
  * every published JointTrajectory, verbatim, with publish sim + monotonic
    wall timestamps
  * loopback arrival sim + monotonic wall timestamps for the same messages
  * /arm_controller/controller_state at 500 Hz: reference pos/vel/acc,
    feedback pos/vel, error pos/vel, output pos, and the measured LENGTH of
    every array so an empty array is recorded as empty and never as zeros
  * /joint_states at 500 Hz: measured position and velocity
  * sim-time and monotonic wall-clock stamps on every sample
  * a pre-run quiescent window, for the measured-velocity noise floor
  * tracking error, evaluated live against the abort threshold

Usage (single run, launches its own rclpy context; sim must already be up):
    python3 scripts/chunk_safety/cs03_run_condition.py --condition A2 --rep 1
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from control_msgs.msg import JointTrajectoryControllerState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import cs03_common as C
import cs12_observability as O

N = len(C.ARM_JOINTS)
DEEP_QOS = QoSProfile(depth=4000, reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST)
CMD_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
CLOCK_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class RunnerNode(Node):
    """One node for the whole campaign: the sim is launched once and every
    repetition reuses this node, so sampling, QoS and queue depth are
    byte-identical across all five conditions."""

    def __init__(self):
        super().__init__("cs03_runner",
                         parameter_overrides=[Parameter("use_sim_time",
                                                        Parameter.Type.BOOL, True)])
        self.recording = False
        self.cs_rows: list[tuple] = []
        self.js_rows: list[tuple] = []
        self.loopback: list[dict] = []
        self.sim_now = 0.0
        self.latest_cs: tuple | None = None
        self.latest_js: tuple | None = None

        self.create_subscription(JointTrajectoryControllerState,
                                 C.TOPIC_CONTROLLER_STATE, self._on_cs, DEEP_QOS)
        self.create_subscription(JointState, C.TOPIC_JOINT_STATES,
                                 self._on_js, DEEP_QOS)
        self.create_subscription(Clock, C.TOPIC_CLOCK, self._on_clock, CLOCK_QOS)
        self.create_subscription(JointTrajectory, C.TOPIC_COMMAND,
                                 self._on_loopback, CMD_QOS)
        self.pub = self.create_publisher(JointTrajectory, C.TOPIC_COMMAND, CMD_QOS)

    # -- callbacks kept deliberately trivial: raw append, no processing -----

    def _on_clock(self, msg: Clock) -> None:
        self.sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_cs(self, m: JointTrajectoryControllerState) -> None:
        row = (
            _stamp(m.header), time.monotonic(),
            # reference.time_from_start is the sampled trajectory point's own
            # time inside the trajectory the controller is currently executing.
            # It RESETS when a trajectory is replaced, so it is a direct,
            # always-present marker of replacement -- no inference from a
            # discontinuity required. See CS03_EXPERIMENT_CONTRACT.md
            # amendment A1.
            m.reference.time_from_start.sec
            + m.reference.time_from_start.nanosec * 1e-9,
            m.feedback.time_from_start.sec
            + m.feedback.time_from_start.nanosec * 1e-9,
            tuple(m.reference.positions), tuple(m.reference.velocities),
            tuple(m.reference.accelerations),
            tuple(m.feedback.positions), tuple(m.feedback.velocities),
            tuple(m.error.positions), tuple(m.error.velocities),
            tuple(m.output.positions),
            len(m.reference.positions), len(m.reference.velocities),
            len(m.reference.accelerations), len(m.reference.effort),
            len(m.feedback.positions), len(m.feedback.velocities),
            len(m.feedback.accelerations),
            len(m.error.positions), len(m.error.velocities),
            len(m.error.accelerations),
            len(m.output.positions), len(m.output.velocities),
            len(m.output.accelerations),
        )
        self.latest_cs = row
        if self.recording:
            self.cs_rows.append(row)

    def _on_js(self, m: JointState) -> None:
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in C.ARM_JOINTS):
            return
        pos = tuple(float(m.position[idx[j]]) for j in C.ARM_JOINTS)
        vel = (tuple(float(m.velocity[idx[j]]) for j in C.ARM_JOINTS)
               if len(m.velocity) == len(m.name) else tuple())
        row = (_stamp(m.header), time.monotonic(), pos, vel, len(m.velocity),
               len(m.effort))
        self.latest_js = row
        if self.recording:
            self.js_rows.append(row)

    def _on_loopback(self, m: JointTrajectory) -> None:
        if not self.recording:
            return
        self.loopback.append(dict(
            arrival_sim_s=self.sim_now, arrival_wall_monotonic_s=time.monotonic(),
            header_stamp_s=_stamp(m.header), joint_names=list(m.joint_names),
            n_points=len(m.points),
            first_time_from_start_s=(
                m.points[0].time_from_start.sec
                + m.points[0].time_from_start.nanosec * 1e-9) if m.points else None,
            last_time_from_start_s=(
                m.points[-1].time_from_start.sec
                + m.points[-1].time_from_start.nanosec * 1e-9) if m.points else None,
            first_positions=list(m.points[0].positions) if m.points else None,
            first_velocities=list(m.points[0].velocities) if m.points else None,
            last_velocities=list(m.points[-1].velocities) if m.points else None,
        ))

    # -- helpers ----------------------------------------------------------

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)

    def publish(self, chunk: C.Chunk) -> dict:
        msg = JointTrajectory()
        msg.header.stamp.sec = 0          # "start now" -- contract section 2.3
        msg.header.stamp.nanosec = 0
        msg.joint_names = list(C.ARM_JOINTS)
        for pt in chunk.points:
            p = JointTrajectoryPoint()
            p.positions = list(pt.positions)
            p.velocities = list(pt.velocities)
            p.time_from_start.sec = int(pt.time_from_start_s)
            p.time_from_start.nanosec = int(round(
                (pt.time_from_start_s - int(pt.time_from_start_s)) * 1e9))
            msg.points.append(p)
        wall_before = time.monotonic()
        sim_before = self.sim_now
        self.pub.publish(msg)
        wall_after = time.monotonic()
        return dict(
            chunk_index=chunk.index, condition=chunk.condition,
            nominal_offset_s=chunk.nominal_offset_s,
            publish_sim_s=sim_before, publish_wall_monotonic_s=wall_before,
            publish_call_duration_s=wall_after - wall_before,
            header_stamp_s=0.0, n_points=len(chunk.points),
            pos_offset_applied=list(chunk.pos_offset_applied),
            vel_offset_applied=list(chunk.vel_offset_applied),
            points=[dict(time_from_start_s=pt.time_from_start_s,
                         positions=list(pt.positions),
                         velocities=list(pt.velocities)) for pt in chunk.points],
        )

    def measured(self) -> tuple[list[float], list[float]] | None:
        if self.latest_js is None:
            return None
        _, _, pos, vel, _, _ = self.latest_js
        return list(pos), (list(vel) if vel else [float("nan")] * N)

    def reference_now(self) -> list[float] | None:
        if self.latest_cs is None:
            return None
        ref = self.latest_cs[4]
        return list(ref) if len(ref) == N else None

    def settle(self, target: list[float], timeout_s: float) -> dict:
        """Measured settle: within position AND velocity tolerance of target,
        continuously for SETTLE_HOLD_S. Never a fixed sleep."""
        t0 = time.monotonic()
        hold_from = None
        last: dict = {}
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.002)
            m = self.measured()
            if m is None:
                continue
            pos, vel = m
            perr = max(abs(pos[i] - target[i]) for i in range(N))
            vmax = max((abs(v) for v in vel if not math.isnan(v)), default=float("inf"))
            last = dict(max_pos_err_rad=perr, max_abs_vel_rad_s=vmax)
            if perr <= C.SETTLE_POS_TOL_RAD and vmax <= C.SETTLE_VEL_TOL_RAD_S:
                hold_from = hold_from or time.monotonic()
                if time.monotonic() - hold_from >= C.SETTLE_HOLD_S:
                    return dict(settled=True, elapsed_s=time.monotonic() - t0, **last)
            else:
                hold_from = None
        return dict(settled=False, elapsed_s=time.monotonic() - t0, **last)

    def hold_here(self) -> None:
        """Stop motion by commanding a one-point trajectory at the measured
        posture. Used on abort only."""
        m = self.measured()
        if m is None:
            return
        pos, _ = m
        chunk = C.Chunk(index=-3, condition="ABORT_HOLD", nominal_offset_s=0.0,
                        points=[C.ChunkPoint(0.5, list(pos), [0.0] * N)],
                        pos_offset_applied=[0.0] * N, vel_offset_applied=[0.0] * N)
        self.publish(chunk)


# --------------------------------------------------------------------------

CS_HEADER = (["sim_time_s", "wall_monotonic_s",
              "ref_time_from_start_s", "fb_time_from_start_s"]
             + [f"ref_pos_{j}" for j in C.ARM_JOINTS]
             + [f"ref_vel_{j}" for j in C.ARM_JOINTS]
             + [f"ref_acc_{j}" for j in C.ARM_JOINTS]
             + [f"fb_pos_{j}" for j in C.ARM_JOINTS]
             + [f"fb_vel_{j}" for j in C.ARM_JOINTS]
             + [f"err_pos_{j}" for j in C.ARM_JOINTS]
             + [f"err_vel_{j}" for j in C.ARM_JOINTS]
             + [f"out_pos_{j}" for j in C.ARM_JOINTS]
             + ["len_ref_pos", "len_ref_vel", "len_ref_acc", "len_ref_eff",
                "len_fb_pos", "len_fb_vel", "len_fb_acc",
                "len_err_pos", "len_err_vel", "len_err_acc",
                "len_out_pos", "len_out_vel", "len_out_acc"])

JS_HEADER = (["sim_time_s", "wall_monotonic_s"]
             + [f"meas_pos_{j}" for j in C.ARM_JOINTS]
             + [f"meas_vel_{j}" for j in C.ARM_JOINTS]
             + ["len_velocity", "len_effort"])


def _blank(k: int) -> list[str]:
    return [""] * k


def write_cs_csv(path: Path, rows: list[tuple]) -> None:
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(CS_HEADER)
        for r in rows:
            (sim, wall, rtfs, ftfs, rp, rv, ra, fp, fv, ep, ev, op,
             lrp, lrv, lra, lre, lfp, lfv, lfa, lep, lev, lea,
             lop, lov, loa) = r
            # An EMPTY array is written as empty CSV cells, never as 0.0.
            def cells(vec):
                return list(vec) if len(vec) == N else _blank(N)
            w.writerow([f"{sim:.9f}", f"{wall:.9f}",
                        f"{rtfs:.9f}", f"{ftfs:.9f}"]
                       + cells(rp) + cells(rv) + cells(ra)
                       + cells(fp) + cells(fv)
                       + cells(ep) + cells(ev) + cells(op)
                       + [lrp, lrv, lra, lre, lfp, lfv, lfa,
                          lep, lev, lea, lop, lov, loa])


def write_js_csv(path: Path, rows: list[tuple]) -> None:
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(JS_HEADER)
        for sim, wall, pos, vel, lv, le in rows:
            w.writerow([f"{sim:.9f}", f"{wall:.9f}"]
                       + list(pos)
                       + (list(vel) if len(vel) == N else _blank(N))
                       + [lv, le])


# --------------------------------------------------------------------------

def run_one(node: RunnerNode, condition: str, rep: int, out_dir: Path,
            verbose: bool = True, *, plan_override: list[C.Chunk] | None = None,
            condition_description: str | None = None,
            abort_velocity_rad_s: float | None = None,
            require_initial_observability: bool = False,
            preposition: C.Chunk | None = None,
            target_final_override: list[float] | None = None) -> dict:
    """Execute one (condition, repetition) and write its raw evidence.

    Returns a run record. `aborted` / `invalid_reasons` are populated rather
    than raising, so a bad run is recorded instead of disappearing.

    `preposition` (CS3R only) is one additional trajectory published AFTER the
    measured P0 settle and BEFORE the quiescent window, and settled against
    its own final waypoint. It exists because a plan whose commanded
    waypoints carry a constant position offset starts |offset| away from the
    robot, and the controller's interpolation across that first seam is what
    aborted CS3's Z4 run. The default is None, so every CS0.3, CS1/CS2 and
    CS12R call is unaffected. It is published through the same `publish`
    path as every other trajectory and settled with the same measured
    `settle`, never a fixed sleep; its negative chunk index keeps it out of
    the published-chunk count and the publication-jitter accounting, exactly
    like the homing chunk.

    `target_final_override` (CS3R only) replaces P0+DELTA as the posture the
    recorded endpoint error is measured against, for a plan that was
    deliberately shifted away from P0+DELTA. Reporting a shifted plan's
    endpoint against the unshifted target would record the offset itself as
    an error. The default is None, which keeps the frozen P0+DELTA target.
    """
    if condition not in C.CONDITIONS and plan_override is None:
        raise ValueError(f"unknown condition {condition!r}")
    # CS1/CS2 supplies a plan while retaining this validated run/telemetry
    # path. A normal CS0.3 call still builds the identical frozen plan.
    plan = C.build_plan(condition, C.load_p0()) if plan_override is None else plan_override
    if not plan or [ch.index for ch in plan] != list(range(len(plan))):
        raise ValueError("plan must have consecutive chunk indices starting at zero")
    out_dir.mkdir(parents=True, exist_ok=True)
    p0 = C.load_p0()
    target_final = ([p0[i] + C.DELTA[i] for i in range(N)]
                    if target_final_override is None
                    else [float(v) for v in target_final_override])
    if len(target_final) != N:
        raise ValueError("target_final_override must be six joint values")

    record: dict = dict(
        condition=condition, condition_description=(condition_description or
            C.CONDITION_DESC.get(condition, condition)),
        repetition=rep, started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        p0=p0, delta=C.DELTA, target_final=target_final,
        contract=dict(
            chunk_period_s=C.CHUNK_PERIOD_S, chunk_horizon_s=C.CHUNK_HORIZON_S,
            chunk_sample_dt_s=C.CHUNK_SAMPLE_DT_S, motion_T_s=C.MOTION_T_S,
            n_chunks=len(plan),
            eps_pos_rad=C.EPS_POS_RAD, eps_vel_rad_s=C.EPS_VEL_RAD_S,
            abort_tracking_err_rad=C.ABORT_TRACKING_ERR_RAD,
            abort_velocity_rad_s=abort_velocity_rad_s,
            header_stamp="zero (controller start-now mode)"),
        target_final_overridden=target_final_override is not None,
        aborted=False, abort_reason=None, invalid_reasons=[],
    )

    # ---- build and bounds-check the whole plan BEFORE publishing anything --
    record["envelope_check"] = C.assert_plan_within_envelope(plan, p0)

    # ---- identical starting conditions ------------------------------------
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
            print(f"    {condition} rep{rep}: INVALID (settle failed)", flush=True)
        return record

    # ---- CS3R prepositioning transition, if one was supplied -------------
    # Published and SETTLED before the quiescent window, so the noise floor,
    # the pre-command readiness gate and chunk 0's adoption are all taken at
    # the posture the plan was actually certified from.
    if preposition is not None:
        if not preposition.points:
            raise ValueError("preposition chunk has no waypoints")
        if preposition.index >= 0:
            raise ValueError("preposition chunk index must be negative so it "
                             "is excluded from the published chunk count")
        goal = list(preposition.points[-1].positions)
        if len(goal) != N:
            raise ValueError("preposition chunk waypoints must be six joints")
        record["preposition"] = dict(
            chunk_index=preposition.index, condition=preposition.condition,
            n_points=len(preposition.points),
            duration_s=preposition.points[-1].time_from_start_s,
            pos_offset_applied=list(preposition.pos_offset_applied),
            target=goal,
            publication=node.publish(preposition))
        settled = node.settle(goal, C.SETTLE_TIMEOUT_S
                              + preposition.points[-1].time_from_start_s)
        record["preposition"]["settle"] = settled
        if not settled["settled"]:
            record["invalid_reasons"].append(
                f"prepositioning transition did not settle: {settled}")
            C.save_json(out_dir / "run_record.json", record)
            if verbose:
                print(f"    {condition} rep{rep}: INVALID (preposition settle "
                      f"failed)", flush=True)
            return record

    # ---- quiescent window: the measured-velocity noise floor --------------
    node.cs_rows, node.js_rows, node.loopback = [], [], []
    node.recording = True
    node.spin(C.QUIESCENT_SAMPLE_S)
    quiescent_cs = list(node.cs_rows)
    quiescent_js = list(node.js_rows)
    node.cs_rows, node.js_rows, node.loopback = [], [], []

    if require_initial_observability:
        # Capture is already continuous. Wait for actual callbacks from the
        # controller and a progressing /clock before publishing chunk 0.
        capture_start_wall = time.monotonic()
        clock_start = node.sim_now
        deadline = capture_start_wall + O.CAPTURE_READY_WALL_TIMEOUT_S
        while True:
            publishers = node.count_publishers(C.TOPIC_CONTROLLER_STATE)
            if O.capture_ready(node.cs_rows, capture_start_wall_s=capture_start_wall,
                               clock_start_s=clock_start, clock_now_s=node.sim_now,
                               publisher_count=publishers, joint_count=N):
                record["initial_observability"] = dict(
                    ready=True, publisher_count=publishers,
                    capture_start_wall_s=capture_start_wall,
                    clock_start_sim_s=clock_start, clock_ready_sim_s=node.sim_now,
                    readiness_controller_samples=len(node.cs_rows))
                break
            if time.monotonic() >= deadline:
                node.recording = False
                reason = "bounded pre-command controller/clock capture readiness failed"
                tag = f"{condition}_rep{rep}"
                write_cs_csv(out_dir / f"{tag}_precommand_controller_state.csv",
                             list(node.cs_rows))
                write_js_csv(out_dir / f"{tag}_precommand_joint_states.csv",
                             list(node.js_rows))
                write_cs_csv(out_dir / f"{tag}_quiescent_controller_state.csv",
                             quiescent_cs)
                write_js_csv(out_dir / f"{tag}_quiescent_joint_states.csv",
                             quiescent_js)
                record.update(aborted=True, abort_reason=reason,
                              initial_observability=dict(
                                  ready=False, publisher_count=publishers,
                                  capture_start_wall_s=capture_start_wall,
                                  clock_start_sim_s=clock_start,
                                  clock_last_sim_s=node.sim_now,
                                  controller_samples=len(node.cs_rows),
                                  timeout_wall_s=O.CAPTURE_READY_WALL_TIMEOUT_S))
                record["invalid_reasons"].append(reason)
                C.save_json(out_dir / "run_record.json", record)
                return record
            rclpy.spin_once(node, timeout_sec=0.002)

    # ---- publish the plan on the frozen sim-time grid ---------------------
    published: list[dict] = []
    t0_sim: float | None = None
    abort = None
    max_abs_err = 0.0
    max_abs_err_joint = None
    next_k = 0
    n_chunks = len(plan)
    deadline_wall = time.monotonic() + (C.MOTION_T_S + C.RUN_TRAILING_S) * 3.0 + 30.0

    while True:
        rclpy.spin_once(node, timeout_sec=0.002)
        sim = node.sim_now
        if sim <= 0.0:
            # /clock not yet seen; publishing now would stamp t0 at zero and
            # make every chunk interval meaningless. Wait for the clock.
            if time.monotonic() > deadline_wall:
                abort = "no /clock sample before the wall-clock deadline"
                break
            continue
        if t0_sim is None and next_k == 0:
            if require_initial_observability:
                prior = node.cs_rows[-1]
                record["initial_observability"]["precommand_sample_count"] = len(node.cs_rows)
                record["initial_observability"]["preceding_reference"] = dict(
                    sim_time_s=prior[0], wall_monotonic_s=prior[1],
                    time_from_start_s=prior[2], positions=list(prior[4]),
                    velocities=list(prior[5]))
            rec = node.publish(plan[0])
            t0_sim = rec["publish_sim_s"]
            published.append(rec)
            next_k = 1
            if verbose:
                print(f"    {condition} rep{rep}: chunk 0 at sim {t0_sim:.3f}", flush=True)
            continue
        if next_k < n_chunks and sim >= t0_sim + next_k * C.CHUNK_PERIOD_S:
            published.append(node.publish(plan[next_k]))
            next_k += 1

        # live tracking-error guard
        ref = node.reference_now()
        meas = node.measured()
        if abort_velocity_rad_s is not None:
            ref_vel = (node.latest_cs[5] if node.latest_cs is not None else ())
            if not math.isfinite(abort_velocity_rad_s) or abort_velocity_rad_s <= 0:
                raise ValueError("abort_velocity_rad_s must be finite and positive")
            if len(ref_vel) != N or any(not math.isfinite(v) for v in ref_vel):
                abort = f"reference velocity unavailable at sim {sim:.3f}"
            elif any(abs(v) > abort_velocity_rad_s for v in ref_vel):
                abort = (f"reference velocity exceeded {abort_velocity_rad_s} rad/s "
                         f"at sim {sim:.3f}")
            if meas is None or any(not math.isfinite(v) for v in meas[1]):
                abort = f"measured velocity unavailable at sim {sim:.3f}"
            elif any(abs(v) > abort_velocity_rad_s for v in meas[1]):
                abort = (f"measured velocity exceeded {abort_velocity_rad_s} rad/s "
                         f"at sim {sim:.3f}")
        if ref is not None and meas is not None:
            for i in range(N):
                e = abs(meas[0][i] - ref[i])
                if e > max_abs_err:
                    max_abs_err, max_abs_err_joint = e, C.ARM_JOINTS[i]
                if e > C.ABORT_TRACKING_ERR_RAD:
                    abort = (f"tracking error {e:.6f} rad on {C.ARM_JOINTS[i]} "
                             f"exceeded {C.ABORT_TRACKING_ERR_RAD} rad at sim {sim:.3f}")
                    break
        if abort:
            break
        if t0_sim is not None and sim >= t0_sim + C.MOTION_T_S + C.RUN_TRAILING_S:
            break
        if time.monotonic() > deadline_wall:
            abort = "wall-clock deadline exceeded while waiting for sim time"
            break

    node.recording = False
    if abort:
        node.hold_here()
        node.spin(1.0)
        record["aborted"] = True
        record["abort_reason"] = abort
        record["invalid_reasons"].append(f"aborted: {abort}")

    cs_rows = list(node.cs_rows)
    js_rows = list(node.js_rows)
    loop = list(node.loopback)
    if require_initial_observability and published:
        first_wall = published[0]["publish_wall_monotonic_s"]
        next_wall = (published[1]["publish_wall_monotonic_s"]
                     if len(published) > 1 else math.inf)
        initial_reset = O.initial_reset_index(cs_rows, first_wall, next_wall)
        record["initial_observability"]["initial_reset_row_index"] = initial_reset
        record["initial_observability"]["initial_reset_observed"] = (
            initial_reset is not None)
        if initial_reset is None:
            record["invalid_reasons"].append(
                "initial adoption transition not observable")

    # ---- raw evidence -----------------------------------------------------
    tag = f"{condition}_rep{rep}"
    write_cs_csv(out_dir / f"{tag}_controller_state.csv", cs_rows)
    write_js_csv(out_dir / f"{tag}_joint_states.csv", js_rows)
    write_cs_csv(out_dir / f"{tag}_quiescent_controller_state.csv", quiescent_cs)
    write_js_csv(out_dir / f"{tag}_quiescent_joint_states.csv", quiescent_js)
    C.save_json(out_dir / f"{tag}_published_commands.json",
                dict(condition=condition, repetition=rep, t0_sim_s=t0_sim,
                     chunks=published))
    C.save_json(out_dir / f"{tag}_loopback.json",
                dict(condition=condition, repetition=rep, messages=loop))

    # ---- publication timing / jitter, measured not assumed ----------------
    pub_timing = []
    for rec in published:
        if rec["chunk_index"] < 0 or t0_sim is None:
            continue
        nominal = t0_sim + rec["chunk_index"] * C.CHUNK_PERIOD_S
        pub_timing.append(dict(
            chunk_index=rec["chunk_index"],
            publish_sim_s=rec["publish_sim_s"],
            nominal_sim_s=nominal,
            jitter_s=rec["publish_sim_s"] - nominal,
            publish_wall_monotonic_s=rec["publish_wall_monotonic_s"]))
    wall_intervals = [published[i]["publish_wall_monotonic_s"]
                      - published[i - 1]["publish_wall_monotonic_s"]
                      for i in range(1, len(published))]
    sim_intervals = [published[i]["publish_sim_s"] - published[i - 1]["publish_sim_s"]
                     for i in range(1, len(published))]

    # ---- final posture ----------------------------------------------------
    final = node.measured()
    final_err = (max(abs(final[0][i] - target_final[i]) for i in range(N))
                 if final else None)

    record.update(
        t0_sim_s=t0_sim,
        chunks_published=len([r for r in published if r["chunk_index"] >= 0]),
        chunks_expected=n_chunks,
        chunks_seen_on_wire=len(loop),
        publication_timing=pub_timing,
        publication_jitter_max_abs_s=(max((abs(p["jitter_s"]) for p in pub_timing),
                                          default=0.0)),
        publication_interval_wall_s=wall_intervals,
        publication_interval_sim_s=sim_intervals,
        controller_state_samples=len(cs_rows),
        joint_states_samples=len(js_rows),
        quiescent_cs_samples=len(quiescent_cs),
        quiescent_js_samples=len(quiescent_js),
        max_abs_tracking_error_rad=max_abs_err,
        max_abs_tracking_error_joint=max_abs_err_joint,
        final_posture=list(final[0]) if final else None,
        final_posture_max_err_rad=final_err,
        final_posture_within_goal_tol=(
            final_err is not None and final_err <= C.CONTROLLER_GOAL_CONSTRAINT_RAD),
        evidence_files=dict(
            controller_state=f"{tag}_controller_state.csv",
            joint_states=f"{tag}_joint_states.csv",
            quiescent_controller_state=f"{tag}_quiescent_controller_state.csv",
            quiescent_joint_states=f"{tag}_quiescent_joint_states.csv",
            published_commands=f"{tag}_published_commands.json",
            loopback=f"{tag}_loopback.json"),
    )
    C.save_json(out_dir / "run_record.json", record)
    if verbose:
        print(f"    {condition} rep{rep}: cs={len(cs_rows)} js={len(js_rows)} "
              f"chunks={record['chunks_published']}/{n_chunks} "
              f"wire={record['chunks_seen_on_wire']} "
              f"max|track err|={max_abs_err:.5f} rad "
              f"final err={final_err:.5f} rad "
              f"jitter<={record['publication_jitter_max_abs_s']*1e3:.1f} ms"
              + ("  ABORTED" if record["aborted"] else ""), flush=True)
    return record


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--condition", required=True, choices=C.CONDITIONS)
    ap.add_argument("--rep", type=int, default=1)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = RunnerNode()
    try:
        node.spin(1.0)
        rec = run_one(node, args.condition, args.rep, Path(args.out))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if not rec["invalid_reasons"] else 1


if __name__ == "__main__":
    sys.exit(main())
