#!/usr/bin/env python3
"""CS0.4 runner: execute one condition x one repetition and record raw data.

Implements exactly what docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md froze.
Characterization only: the sole thing published is
trajectory_msgs/JointTrajectory on /arm_controller/joint_trajectory. No
smoothing, no filtering, no conditioning of any kind is applied to the
commanded data, and no production file is touched.

Captured per run, unchanged from CS0.3 except where the sweep requires more:
  * every published JointTrajectory, verbatim, with publish sim + monotonic
    wall timestamps
  * loopback arrival sim + monotonic wall timestamps for the same messages
  * /arm_controller/controller_state at 500 Hz: reference pos/vel/acc,
    feedback pos/vel, error pos/vel, output pos, and the measured LENGTH of
    every array so an empty array is recorded as empty and never as zeros
  * /joint_states at 500 Hz: measured position and velocity
  * sim-time and monotonic wall-clock stamps on every sample
  * a pre-run quiescent window, for the measured-velocity noise floor
  * tracking error AND measured joint velocity, evaluated live against their
    abort thresholds

WHAT THIS RUNNER ADDS OVER CS0.3's (contract 6.3, 7.2)
  1. A PRE-PUBLICATION blend guard. CS0.3's envelope guard checks commanded
     point values; at dt = 0.010 s the controller internally commands ~1.5
     rad/s during a 10 ms blend while every published point still carries a
     reference velocity below 0.066 rad/s. The envelope guard cannot see
     that, so assert_predicted_blend_safe() reconstructs it from the frozen
     plan and refuses before the first message.
  2. A LIVE measured-velocity abort at 2.0 rad/s, alongside CS0.3's live
     position-tracking abort at 0.15 rad.
  3. A publication grid driven by the CONDITION's period rather than a fixed
     1.0 s, with a jitter tolerance that scales as min(0.050, 0.10*P) --
     CS0.3's flat 50 ms would be 20% of a 0.25 s period.
  4. A deeper subscriber queue (8000), because the run is 11.5 s rather than
     7.5 s. The depth scales with the run, not with the sweep.

Everything else -- QoS, homing, measured settle, the quiescent window, the
zero header stamp, the loopback subscriber, the CSV schema, the
"record the failure, never silently retry" rule -- is CS0.3's, deliberately.

Usage (single run, launches its own rclpy context; sim must already be up):
    python3 scripts/chunk_safety/cs04_run_condition.py --condition B3 --rep 1 \
        --out /tmp/cs04_b3
"""

from __future__ import annotations

import argparse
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

import cs04_common as C

N = C.N
DEEP_QOS = QoSProfile(depth=C.QUEUE_DEPTH, reliability=ReliabilityPolicy.RELIABLE,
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
    byte-identical across all nine conditions."""

    def __init__(self):
        super().__init__("cs04_runner",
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
            # reference.time_from_start is the sampled point's own time inside
            # the trajectory the controller is currently executing. It RESETS
            # when a trajectory is replaced, so it is a direct, always-present
            # marker of replacement -- no inference from a discontinuity
            # required, which matters because a seam that produces no
            # discontinuity must still be findable. See CS0.3 amendment A1 and
            # CS04 contract 2.7.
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
        msg.header.stamp.sec = 0          # "start now" -- contract section 2.5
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
            vmax = max((abs(v) for v in vel if not math.isnan(v)),
                       default=float("inf"))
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
# CSV schema: identical to CS0.3's, so cs03_analyze's loaders read CS0.4
# evidence unchanged and the two milestones' raw data are interchangeable.
# --------------------------------------------------------------------------

# The CSV schema and its writers live in cs04_common, which imports no ROS
# packages, so the "an empty array is written as empty cells, never as zeros"
# rule is covered by the offline self-test. Re-exported here because this is
# where a reader looks for them.
CS_HEADER = C.CS_HEADER
JS_HEADER = C.JS_HEADER
write_cs_csv = C.write_cs_csv
write_js_csv = C.write_js_csv


# --------------------------------------------------------------------------

def run_one(node: RunnerNode, cond_name: str, rep: int, out_dir: Path,
            verbose: bool = True) -> dict:
    """Execute one (condition, repetition) and write its raw evidence.

    Returns a run record. `aborted` / `invalid_reasons` are populated rather
    than raising, so a bad run is RECORDED instead of disappearing. It is
    never silently retried -- the caller decides (contract 7.3).
    """
    cond = C.condition(cond_name)
    out_dir.mkdir(parents=True, exist_ok=True)
    p0 = C.load_p0()
    target_final = [p0[i] + C.DELTA[i] for i in range(N)]
    jitter_tol = C.jitter_tolerance_s(cond.chunk_period_s)

    record: dict = dict(
        condition=cond.name, condition_role=cond.role, repetition=rep,
        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        p0=p0, delta=C.DELTA, target_final=target_final,
        contract=C.contract_snapshot(cond),
        aborted=False, abort_reason=None, invalid_reasons=[],
    )

    # ---- build and bounds-check the whole plan BEFORE publishing anything --
    plan = C.build_plan(cond, p0)
    record["envelope_check"] = C.assert_plan_within_envelope(plan, p0)
    # The guard CS0.3 did not have: the blend is a controller-internal
    # transient that no check on the published points can see.
    if cond.chunked:
        record["predicted_blend_check"] = C.assert_predicted_blend_safe(
            plan, cond, p0)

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
            print(f"    {cond.name} rep{rep}: INVALID (settle failed)", flush=True)
        return record

    # ---- quiescent window: the measured-velocity noise floor --------------
    node.cs_rows, node.js_rows, node.loopback = [], [], []
    node.recording = True
    node.spin(C.QUIESCENT_SAMPLE_S)
    quiescent_cs = list(node.cs_rows)
    quiescent_js = list(node.js_rows)
    node.cs_rows, node.js_rows, node.loopback = [], [], []

    # ---- publish the plan on the condition's own sim-time grid ------------
    published: list[dict] = []
    t0_sim: float | None = None
    abort = None
    max_abs_err = 0.0
    max_abs_err_joint = None
    max_abs_meas_vel = 0.0
    max_abs_meas_vel_joint = None
    next_k = 0
    n_chunks = len(plan)
    period = cond.chunk_period_s if cond.chunked else None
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
            rec = node.publish(plan[0])
            t0_sim = rec["publish_sim_s"]
            published.append(rec)
            next_k = 1
            if verbose:
                print(f"    {cond.name} rep{rep}: chunk 0 at sim {t0_sim:.3f}",
                      flush=True)
            continue
        if period is not None and next_k < n_chunks \
                and sim >= t0_sim + next_k * period:
            published.append(node.publish(plan[next_k]))
            next_k += 1

        # live guards: position tracking error (CS0.3) and measured joint
        # velocity (new in CS0.4, contract 6.3)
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
                    if v > C.ABORT_MEAS_VEL_RAD_S:
                        abort = (f"measured velocity {v:.6f} rad/s on "
                                 f"{C.ARM_JOINTS[i]} exceeded "
                                 f"{C.ABORT_MEAS_VEL_RAD_S} rad/s at "
                                 f"sim {sim:.3f}")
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

    # ---- raw evidence -----------------------------------------------------
    tag = f"{cond.name}_rep{rep}"
    write_cs_csv(out_dir / f"{tag}_controller_state.csv", cs_rows)
    write_js_csv(out_dir / f"{tag}_joint_states.csv", js_rows)
    write_cs_csv(out_dir / f"{tag}_quiescent_controller_state.csv", quiescent_cs)
    write_js_csv(out_dir / f"{tag}_quiescent_joint_states.csv", quiescent_js)
    C.save_json(out_dir / f"{tag}_published_commands.json",
                dict(condition=cond.name, repetition=rep, t0_sim_s=t0_sim,
                     chunks=published))
    C.save_json(out_dir / f"{tag}_loopback.json",
                dict(condition=cond.name, repetition=rep, messages=loop))

    # ---- publication timing / jitter, measured not assumed ----------------
    pub_timing = []
    for rec in published:
        if rec["chunk_index"] < 0 or t0_sim is None or period is None:
            continue
        nominal = t0_sim + rec["chunk_index"] * period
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
    jitter_max = max((abs(p["jitter_s"]) for p in pub_timing), default=0.0)
    if cond.chunked and jitter_max > jitter_tol:
        record["invalid_reasons"].append(
            f"publish jitter {jitter_max * 1e3:.1f} ms exceeded the "
            f"{jitter_tol * 1e3:.1f} ms tolerance for P={cond.chunk_period_s} s")

    # ---- final posture ----------------------------------------------------
    final = node.measured()
    final_err = (max(abs(final[0][i] - target_final[i]) for i in range(N))
                 if final else None)

    record.update(
        t0_sim_s=t0_sim,
        chunks_published=len([r for r in published if r["chunk_index"] >= 0]),
        chunks_expected=n_chunks,
        chunks_seen_on_wire=len(loop),
        seams_expected=cond.n_seams,
        publication_timing=pub_timing,
        publication_jitter_max_abs_s=jitter_max,
        publication_jitter_tolerance_s=jitter_tol,
        publication_interval_wall_s=wall_intervals,
        publication_interval_sim_s=sim_intervals,
        controller_state_samples=len(cs_rows),
        joint_states_samples=len(js_rows),
        quiescent_cs_samples=len(quiescent_cs),
        quiescent_js_samples=len(quiescent_js),
        max_abs_tracking_error_rad=max_abs_err,
        max_abs_tracking_error_joint=max_abs_err_joint,
        max_abs_measured_vel_rad_s=max_abs_meas_vel,
        max_abs_measured_vel_joint=max_abs_meas_vel_joint,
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
        print(f"    {cond.name} rep{rep}: cs={len(cs_rows)} js={len(js_rows)} "
              f"chunks={record['chunks_published']}/{n_chunks} "
              f"wire={record['chunks_seen_on_wire']} "
              f"seams={cond.n_seams} "
              f"max|track err|={max_abs_err:.5f} rad "
              f"max|meas vel|={max_abs_meas_vel:.4f} rad/s "
              f"final err={final_err:.5f} rad "
              f"jitter<={jitter_max * 1e3:.1f}/{jitter_tol * 1e3:.0f} ms"
              + ("  ABORTED" if record["aborted"] else "")
              + ("  INVALID" if record["invalid_reasons"] and not record["aborted"]
                 else ""), flush=True)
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
