#!/usr/bin/env python3
"""CS0.4 preflight: establish the system under test LIVE, before any run.

CS0.4 inherits no runtime fact. docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md
section 0 records what CS0.3 measured so that a disagreement here is visible
AS a disagreement rather than silently becoming the new truth. Every gate
below is measured; none is asserted.

Gates (contract section 1):
  1. arm_controller active; update rate, open_loop_control and
     allow_nonzero_velocity_at_trajectory_end read from the live effective
     parameters and recorded verbatim.
  2. ZERO other publisher on /arm_controller/joint_trajectory; no move_group,
     m3_grasp or MoveIt execution process.
  3. controller_state field population recorded as MEASURED array lengths.
  4. error.velocities identically zero over a moving window -> excluded from
     every metric, for the reason CS0.3 recorded.
  5. Clearance sweep over the FULL commanded envelope at quarter speed.
  6. /clock live, and its quantisation MEASURED rather than assumed to be 1 ms.
  7. Production code unchanged -- checked against the baseline commit, as a
     gate rather than a claim (acceptance criterion 9).

A preflight that does not pass stops the campaign; no condition runs.

    python3 scripts/chunk_safety/cs04_preflight.py --evidence <dir>
"""

from __future__ import annotations

import argparse
import math
import statistics
import subprocess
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

import cs04_common as C

N = C.N
BASELINE = "98401083ff5f6176f2193e3782bef050771516b8"

# Paths CS0.4 is permitted to touch. Anything else changed relative to the
# baseline is a gate failure, not a warning (contract section 9).
ALLOWED_PREFIXES = ("docs/chunk_safety/", "scripts/chunk_safety/")

GATES: list[dict] = []


def gate(name: str, ok: bool, measured, detail: str = "") -> bool:
    GATES.append(dict(gate=name, pass_=bool(ok), measured=measured,
                      detail=detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {measured}"
          + (f"  {detail}" if detail else ""), flush=True)
    return bool(ok)


# --------------------------------------------------------------------------

class PreflightNode(Node):
    def __init__(self):
        super().__init__("cs04_preflight",
                         parameter_overrides=[Parameter("use_sim_time",
                                                        Parameter.Type.BOOL, True)])
        qos = QoSProfile(depth=2000, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.cs: list = []
        self.js: list = []
        self.clock_stamps: list[float] = []
        self.create_subscription(JointTrajectoryControllerState,
                                 C.TOPIC_CONTROLLER_STATE, self._on_cs, qos)
        self.create_subscription(JointState, C.TOPIC_JOINT_STATES,
                                 self._on_js, qos)
        self.create_subscription(
            Clock, C.TOPIC_CLOCK, self._on_clock,
            QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST))

    def _on_clock(self, m: Clock) -> None:
        self.clock_stamps.append(m.clock.sec + m.clock.nanosec * 1e-9)

    def _on_cs(self, m: JointTrajectoryControllerState) -> None:
        self.cs.append(dict(
            stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            lengths=dict(
                ref_pos=len(m.reference.positions),
                ref_vel=len(m.reference.velocities),
                ref_acc=len(m.reference.accelerations),
                ref_eff=len(m.reference.effort),
                fb_pos=len(m.feedback.positions),
                fb_vel=len(m.feedback.velocities),
                fb_acc=len(m.feedback.accelerations),
                err_pos=len(m.error.positions),
                err_vel=len(m.error.velocities),
                err_acc=len(m.error.accelerations),
                out_pos=len(m.output.positions),
                out_vel=len(m.output.velocities),
                out_acc=len(m.output.accelerations)),
            err_vel=list(m.error.velocities),
            fb_vel=list(m.feedback.velocities),
        ))

    def _on_js(self, m: JointState) -> None:
        idx = {n: i for i, n in enumerate(m.name)}
        if all(j in idx for j in C.ARM_JOINTS):
            self.js.append(dict(
                stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                pos=[float(m.position[idx[j]]) for j in C.ARM_JOINTS]))

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)


def sh(args: list[str], timeout: int = 60) -> str:
    try:
        r = subprocess.run(args, env=C.ros_env(), capture_output=True,
                           text=True, timeout=timeout)
        return r.stdout + r.stderr
    except Exception as exc:                                  # pragma: no cover
        return f"ERROR: {exc!r}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--evidence", default=None)
    ap.add_argument("--no-build", action="store_true")
    args = ap.parse_args()
    evidence = Path(args.evidence) if args.evidence else C.evidence_root("preflight")
    evidence.mkdir(parents=True, exist_ok=True)
    print(f"CS0.4 preflight evidence: {evidence}\n", flush=True)

    report: dict = dict(
        milestone="CS0.4", contract="docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md",
        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        git_head=C.git_head(), git_status_porcelain=C.git_status_porcelain(),
        baseline=BASELINE,
        cs03_carried_over_facts=dict(
            update_rate_hz=500.0, control_period_s=0.002,
            open_loop_control=True,
            allow_nonzero_velocity_at_trajectory_end=False,
            adoption_latency_median_s=0.002,
            measured_artefact_floor_rad_s2=4.08,
            min_pad_clearance_m=0.4909,
            max_tracking_error_rad=0.0058,
            source="CS03_RESULTS.md and results/cs03_preflight_report.json",
            note="recorded so a live disagreement is visible AS a "
                 "disagreement; none of these is assumed"),
    )

    # ---- gate 7: production code unchanged (no ROS needed) ----------------
    changed = sh(["git", "-C", str(C.REPO), "diff", "--name-only",
                  BASELINE, "HEAD"]).split()
    untracked_or_dirty = [l[3:] for l in C.git_status_porcelain().splitlines()
                          if l[:2] != "??"]
    offending = sorted({f for f in changed + untracked_or_dirty
                        if f and not f.startswith(ALLOWED_PREFIXES)})
    report["changed_vs_baseline"] = changed
    report["working_tree_modified"] = untracked_or_dirty
    ok_code = gate("production code unchanged vs baseline",
                   not offending,
                   f"{len(changed)} file(s) changed, all inside "
                   f"{ALLOWED_PREFIXES}" if not offending
                   else f"OFFENDING: {offending}")

    # ---- ROS-side gates ---------------------------------------------------
    rclpy.init()
    node = PreflightNode()
    ok = True
    try:
        node.spin(2.0)

        # gate 1: controller state and effective parameters
        ctrl = sh(["ros2", "control", "list_controllers"])
        (evidence / "list_controllers.log").write_text(ctrl)
        active = any(C.ARM_CONTROLLER in line and "active" in line
                     for line in ctrl.splitlines())
        ok &= gate(f"{C.ARM_CONTROLLER} is active", active,
                   "active" if active else ctrl.strip()[:200])

        params = sh(["ros2", "param", "dump", f"/{C.ARM_CONTROLLER}"], timeout=90)
        (evidence / "arm_controller_params.yaml").write_text(params)
        report["arm_controller_params_dump"] = params

        def param_says(key: str, want: str) -> bool:
            for line in params.splitlines():
                if line.strip().startswith(key + ":"):
                    return want in line.split(":", 1)[1].strip().lower()
            return False

        ok &= gate("open_loop_control is true",
                   param_says("open_loop_control", "true"), "from live dump")
        ok &= gate("allow_nonzero_velocity_at_trajectory_end is false "
                   "(the reason every chunk carries a stop tail)",
                   param_says("allow_nonzero_velocity_at_trajectory_end", "false"),
                   "from live dump")

        # gate 6: /clock live, quantisation MEASURED
        steps = sorted({round(node.clock_stamps[i] - node.clock_stamps[i - 1], 9)
                        for i in range(1, len(node.clock_stamps))})
        q = min((s for s in steps if s > 0), default=float("nan"))
        report["clock_observed_steps_s"] = steps[:20]
        report["clock_quantisation_s"] = q
        ok &= gate("/clock is live", len(node.clock_stamps) > 50,
                   f"{len(node.clock_stamps)} samples")
        ok &= gate("/clock quantisation measured (not assumed)",
                   not math.isnan(q) and q <= 0.002,
                   f"{q * 1e3:.3f} ms" if not math.isnan(q) else "unmeasured",
                   "CS0.3 reported 1 ms")

        # gate 1b: sampling rate measured from controller_state
        if len(node.cs) > 100:
            span = node.cs[-1]["stamp"] - node.cs[0]["stamp"]
            rate = (len(node.cs) - 1) / span if span > 0 else float("nan")
            report["controller_state_measured_rate_hz"] = rate
            ok &= gate("controller_state arrives at ~500 Hz",
                       abs(rate - C.CONTROLLER_UPDATE_RATE_HZ) < 25.0,
                       f"{rate:.1f} Hz")
        else:
            ok &= gate("controller_state arrives at ~500 Hz", False,
                       f"only {len(node.cs)} samples")

        # gate 3: field population, as MEASURED lengths
        pop = {}
        for row in node.cs:
            for k, v in row["lengths"].items():
                pop.setdefault(k, set()).add(v)
        pop = {k: sorted(v) for k, v in pop.items()}
        report["controller_state_field_population"] = pop
        ok &= gate("reference pos/vel/acc are all populated with 6 entries",
                   pop.get("ref_pos") == [6] and pop.get("ref_vel") == [6]
                   and pop.get("ref_acc") == [6], str(pop))
        ok &= gate("reference.effort is empty, as CS0.3 observed",
                   pop.get("ref_eff") == [0], str(pop.get("ref_eff")))

        # gate 4: the error.velocities trap
        allv = [v for row in node.cs for v in row["err_vel"]]
        zero = all(v == 0.0 for v in allv) if allv else None
        report["error_velocities_identically_zero"] = zero
        report["error_velocities_excluded_from_all_metrics"] = True
        ok &= gate("error.velocities is identically zero, so it is EXCLUDED "
                   "and is not evidence of zero velocity error",
                   zero is True, f"{len(allv)} values, all zero" if zero
                   else f"NON-ZERO present ({len(allv)} values)")

        # gate 2: no competing command producer
        pubs = sh(["ros2", "topic", "info", C.TOPIC_COMMAND, "--verbose"])
        (evidence / "command_topic_info.log").write_text(pubs)
        n_pub = None
        for line in pubs.splitlines():
            if "Publisher count" in line:
                n_pub = int(line.split(":")[1].strip())
        nodes = sh(["ros2", "node", "list"])
        (evidence / "node_list.log").write_text(nodes)
        competing = [n for n in ("move_group", "m3_grasp",
                                 "moveit_simple_controller_manager")
                     if n in nodes]
        report["command_topic_publisher_count"] = n_pub
        report["competing_nodes"] = competing
        ok &= gate("publisher count on the command topic is 0 before the "
                   "harness connects", n_pub == 0, str(n_pub))
        ok &= gate("no move_group / m3_grasp / MoveIt execution process",
                   not competing, str(competing) if competing else "none")

        # gate 5: clearance sweep over the FULL commanded envelope
        sweep = clearance_sweep(node, evidence)
        report["clearance_sweep"] = sweep
        ok &= gate("minimum gripper-pad clearance above the table",
                   sweep.get("min_clearance_m", -1.0) >= C.MIN_PAD_CLEARANCE_M,
                   f"{sweep.get('min_clearance_m', float('nan')):.4f} m",
                   f"floor {C.MIN_PAD_CLEARANCE_M} m; CS0.3 measured 0.4909 m "
                   f"over an identical envelope")

        # The frozen matrix's own static guards, exercised here so a campaign
        # never discovers a refusal halfway through.
        p0 = C.load_p0()
        matrix = []
        for cond in C.CONDITION_LIST:
            plan = C.build_plan(cond, p0)
            env = C.assert_plan_within_envelope(plan, p0)
            blend = (C.assert_predicted_blend_safe(plan, cond, p0)
                     if cond.chunked else None)
            matrix.append(dict(
                condition=cond.name,
                contract=C.contract_snapshot(cond),
                commanded_abs_vel_max=max(env["commanded_abs_vel_max"]),
                predicted_peak_blend_vel_rad_s=(
                    blend["predicted_peak_blend_vel_rad_s"] if blend else 0.0),
                predicted_peak_seam_acc_rad_s2=(
                    blend["predicted_peak_seam_acc_rad_s2"] if blend else 0.0)))
        report["frozen_matrix"] = matrix
        worst_blend = max(m["predicted_peak_blend_vel_rad_s"] for m in matrix)
        ok &= gate("every frozen condition passes the envelope and "
                   "predicted-blend guards", True,
                   f"worst predicted blend velocity {worst_blend:.4f} rad/s "
                   f"vs {C.BLEND_VEL_REFUSE_RAD_S} rad/s refusal")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    report["gates"] = GATES
    report["all_gates_pass"] = bool(ok and ok_code)
    report["finished_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    C.save_json(evidence / "cs04_preflight_report.json", report)
    print(f"\npreflight: {'PASS' if report['all_gates_pass'] else 'FAIL'} "
          f"({sum(1 for g in GATES if g['pass_'])}/{len(GATES)} gates)",
          flush=True)
    return 0 if report["all_gates_pass"] else 1


def clearance_sweep(node: PreflightNode, evidence: Path) -> dict:
    """Drive P0 -> P0+Delta -> P0 at a quarter of the experiment's speed while
    sampling the gripper pads from TF. Measured, never assumed -- even though
    CS0.4's envelope is identical to CS0.3's (contract 2.1)."""
    from rclpy.duration import Duration
    from tf2_ros import Buffer, TransformListener
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    buf = Buffer()
    TransformListener(buf, node)
    pub = node.create_publisher(
        JointTrajectory, C.TOPIC_COMMAND,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                   history=HistoryPolicy.KEEP_LAST))
    node.spin(1.5)

    p0 = C.load_p0()
    quarter_T = 4.0 * C.MOTION_T_S          # quarter speed, out and back
    msg = JointTrajectory()
    msg.header.stamp.sec = 0
    msg.joint_names = list(C.ARM_JOINTS)
    n_steps = int(round(quarter_T / 0.05))
    for j in range(1, n_steps + 1):
        tfs = j * 0.05
        # triangle in normalised time: 0 -> 1 -> 0, quintic-smoothed
        u = tfs / quarter_T
        tau = 2.0 * u if u <= 0.5 else 2.0 * (1.0 - u)
        s, d1, _, _ = C.quintic_s(tau)
        sgn = 1.0 if u <= 0.5 else -1.0
        pt = JointTrajectoryPoint()
        pt.positions = [p0[i] + C.DELTA[i] * s for i in range(N)]
        pt.velocities = [C.DELTA[i] * d1 * sgn * 2.0 / quarter_T
                         for i in range(N)]
        pt.time_from_start.sec = int(tfs)
        pt.time_from_start.nanosec = int(round((tfs - int(tfs)) * 1e9))
        msg.points.append(pt)
    msg.points[-1].velocities = [0.0] * N
    pub.publish(msg)

    samples = []
    end = time.monotonic() + quarter_T + 4.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.002)
        row = {}
        for frame in ("pad_fixed_link", "pad_moving_link"):
            try:
                tr = buf.lookup_transform("world", frame,
                                          rclpy.time.Time(),
                                          timeout=Duration(seconds=0))
                row[frame] = tr.transform.translation.z
            except Exception:
                continue
        if len(row) == 2:
            samples.append(row)
    heights = [v for row in samples for v in row.values()]
    C.save_json(evidence / "clearance_sweep_samples.json",
                dict(n=len(samples), samples=samples[:2000]))
    if not heights:
        return dict(usable=False, reason="no TF samples for the gripper pads",
                    n_samples=0)
    min_h = min(heights)
    return dict(usable=True, n_samples=len(samples),
                table_surface_z_m=C.TABLE_SURFACE_Z_M,
                min_pad_height_m=min_h,
                min_clearance_m=min_h - C.TABLE_SURFACE_Z_M,
                mean_pad_height_m=statistics.fmean(heights),
                required_floor_m=C.MIN_PAD_CLEARANCE_M)


if __name__ == "__main__":
    sys.exit(main())
