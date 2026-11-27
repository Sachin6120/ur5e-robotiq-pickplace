#!/usr/bin/env python3
"""CS0.3 preflight: verify the system under test before anything is measured.

Asserts preconditions instead of assuming them, in the style of
scripts/lib/gz_settle.sh. Requires a sim already launched with
gripper_model:=parallel_jaw and NO move_group / m3_grasp running.

Checks, in order:
  1. Repository state: branch, HEAD, tracked-file cleanliness, and that the
     eight historical untracked scripts are all still present.
  2. Workspace build status.
  3. Installed controller identity and effective runtime parameters.
  4. Command-producer census on /arm_controller/joint_trajectory.
  5. Topic existence, type, QoS, joint names and -- importantly -- which
     message fields are actually populated vs EMPTY. Empty derivative arrays
     are recorded as empty; they are never read as zeros.
  6. /clock progression.
  7. Controller activation state.
  8. Bounded-motion clearance sweep: drive the arm slowly through the frozen
     motion envelope and measure the minimum gripper-pad height above the
     table surface. This is the collision-free evidence for the envelope the
     contract then freezes.

Usage:
    python3 scripts/chunk_safety/cs03_preflight.py [--evidence DIR] [--no-sweep]
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from control_msgs.msg import JointTrajectoryControllerState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import cs03_common as C

HISTORICAL_UNTRACKED = [
    "scripts/audit_c3b_geometry.py",
    "scripts/audit_replacement_orientation.py",
    "scripts/probe_c3c_despawn_respawn.py",
    "scripts/probe_c3c_hold_and_contact.py",
    "scripts/probe_c3c_hold_integration.py",
    "scripts/probe_c3c_phase2_offline.py",
    "scripts/probe_r1_pose_census.py",
    "scripts/validate_perception_readiness.py",
]
EXPECTED_BRANCH = "feature/chunk-safety"
EXPECTED_BASELINE = "98401083ff5f6176f2193e3782bef050771516b8"
PAD_LINKS = ("pad_fixed_link", "pad_moving_link")
WORLD_FRAME = "world"


def sh(args, timeout=60):
    p = subprocess.run(args, env=C.ros_env(), capture_output=True, text=True, timeout=timeout)
    return dict(argv=args, returncode=p.returncode, stdout=p.stdout, stderr=p.stderr)


def bash(cmd, timeout=60):
    return sh(["bash", "-lc", cmd], timeout=timeout)


# --------------------------------------------------------------------------
# 1-2. Repository and build
# --------------------------------------------------------------------------

# CS0.3 is allowed to add exactly these two trees and nothing else. Every
# other tracked path must be byte-identical to the baseline commit, both in
# HEAD and in the working tree -- that is what "existing production code
# unchanged" means, and it is checked against the baseline rather than merely
# asserting that `git status` is quiet.
CS03_OWN_PATHS = ("docs/chunk_safety/", "scripts/chunk_safety/")


def _is_cs03_path(path: str) -> bool:
    return any(path.startswith(pref) for pref in CS03_OWN_PATHS)


def check_repo() -> dict:
    def git(*args, ok_codes=(0,)):
        r = subprocess.run(["git", "-C", str(C.REPO), *args],
                           capture_output=True, text=True)
        return r

    branch = git("branch", "--show-current").stdout.strip()
    head = C.git_head()
    porcelain = C.git_status_porcelain()
    tracked_dirty = [ln for ln in porcelain.splitlines() if not ln.startswith("??")]
    untracked = sorted(ln[3:] for ln in porcelain.splitlines() if ln.startswith("??"))

    # Untracked paths git reports as directories (trailing /) cover their files.
    def covered(path: str) -> bool:
        return any(path == u or (u.endswith("/") and path.startswith(u)) for u in untracked)

    missing_hist = [p for p in HISTORICAL_UNTRACKED if not (C.REPO / p).is_file()]
    unlisted_hist = [p for p in HISTORICAL_UNTRACKED if not covered(p)]

    # Baseline provenance: HEAD must be the baseline or a descendant of it.
    anc = git("merge-base", "--is-ancestor", EXPECTED_BASELINE, "HEAD")
    baseline_is_ancestor = (anc.returncode == 0)

    # Committed-since-baseline and working-tree changes, partitioned.
    since = [ln for ln in git("diff", "--name-only", EXPECTED_BASELINE, "HEAD")
             .stdout.splitlines() if ln]
    dirty_paths = [ln[3:].strip() for ln in tracked_dirty]
    changed_all = sorted(set(since) | set(dirty_paths))
    changed_outside = [p for p in changed_all if not _is_cs03_path(p)]
    untracked_outside = [u for u in untracked if not _is_cs03_path(u)]
    # The eight historical untracked scripts are expected to stay untracked.
    untracked_outside_unexpected = [
        u for u in untracked_outside
        if not any(h == u or (u.endswith("/") and h.startswith(u))
                   for h in HISTORICAL_UNTRACKED)]

    return dict(
        branch=branch, branch_ok=(branch == EXPECTED_BRANCH),
        head=head, baseline_expected=EXPECTED_BASELINE,
        head_is_baseline=(head == EXPECTED_BASELINE),
        baseline_is_ancestor_of_head=baseline_is_ancestor,
        commits_since_baseline=len([ln for ln in git(
            "rev-list", f"{EXPECTED_BASELINE}..HEAD").stdout.splitlines() if ln]),
        tracked_files_clean=(not tracked_dirty),
        tracked_dirty_entries=tracked_dirty,
        changed_vs_baseline_all=changed_all,
        changed_vs_baseline_outside_cs03=changed_outside,
        production_code_unchanged_vs_baseline=(not changed_outside),
        cs03_own_paths=list(CS03_OWN_PATHS),
        untracked_entries=untracked,
        untracked_outside_cs03=untracked_outside,
        untracked_outside_cs03_unexpected=untracked_outside_unexpected,
        historical_untracked_expected=HISTORICAL_UNTRACKED,
        historical_untracked_present_on_disk=(not missing_hist),
        historical_untracked_missing_on_disk=missing_hist,
        historical_untracked_still_untracked=(not unlisted_hist),
        historical_untracked_not_listed=unlisted_hist,
    )


def check_build() -> dict:
    ws = C.REPO.parents[1] if C.REPO.parent.name == "src" else C.REPO
    res = bash(f"cd {ws} && source /opt/ros/jazzy/setup.bash && "
               f"colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release",
               timeout=900)
    return dict(workspace=str(ws), returncode=res["returncode"],
                ok=(res["returncode"] == 0), tail=res["stdout"][-2000:],
                stderr_tail=res["stderr"][-2000:])


# --------------------------------------------------------------------------
# 3-4. Controller identity, parameters, producers
# --------------------------------------------------------------------------

def check_controller_install() -> dict:
    ver = bash("source /opt/ros/jazzy/setup.bash && "
               "ros2 pkg xml joint_trajectory_controller | "
               "grep -m1 '<version>' | sed 's/.*<version>\\(.*\\)<\\/version>.*/\\1/'")
    debs = bash("dpkg -l | grep -E "
                "'ros-jazzy-joint-trajectory-controller|ros-jazzy-controller-manager |"
                "ros-jazzy-ros2-control ' | awk '{print $2\" \"$3}'")
    hdr = Path("/opt/ros/jazzy/include/joint_trajectory_controller/"
               "joint_trajectory_controller_parameters.hpp")
    defaults = {}
    if hdr.is_file():
        for line in hdr.read_text().splitlines():
            for name in ("open_loop_control", "interpolate_from_desired_state",
                         "interpolation_method", "allow_nonzero_velocity_at_trajectory_end",
                         "allow_integration_in_goal_trajectories",
                         "set_last_command_interface_value_as_state_on_activation"):
                stripped = line.strip()
                if stripped.startswith(("bool " + name, "std::string " + name)) and "=" in stripped:
                    defaults.setdefault(name, stripped.rstrip(";"))
    return dict(
        jtc_version=ver["stdout"].strip(),
        installed_packages=debs["stdout"].strip().splitlines(),
        generated_parameter_header=str(hdr),
        generated_parameter_header_present=hdr.is_file(),
        library=str(Path("/opt/ros/jazzy/lib/libjoint_trajectory_controller.so")),
        library_present=Path("/opt/ros/jazzy/lib/libjoint_trajectory_controller.so").is_file(),
        upstream_defaults_from_installed_header=defaults,
    )


EFFECTIVE_PARAMS_OF_INTEREST = (
    "interpolation_method", "open_loop_control", "interpolate_from_desired_state",
    "command_interfaces", "state_interfaces", "joints", "allow_partial_joints_goal",
    "allow_nonzero_velocity_at_trajectory_end", "allow_integration_in_goal_trajectories",
    "set_last_command_interface_value_as_state_on_activation",
    "action_monitor_rate", "cmd_timeout", "update_rate", "use_sim_time",
)


def check_effective_params(evidence: Path) -> dict:
    dump = bash("source /opt/ros/jazzy/setup.bash && "
                f"source {C.REPO.parents[1]}/install/setup.bash && "
                f"ros2 param dump /{C.ARM_CONTROLLER}", timeout=60)
    (evidence / "arm_controller_params.yaml").write_text(dump["stdout"] + dump["stderr"])
    import yaml
    parsed = {}
    try:
        parsed = (yaml.safe_load(dump["stdout"]) or {}).get(
            f"/{C.ARM_CONTROLLER}", {}).get("ros__parameters", {})
    except Exception as exc:
        parsed = {"PARSE_ERROR": str(exc)}
    effective = {k: parsed.get(k, "<ABSENT>") for k in EFFECTIVE_PARAMS_OF_INTEREST}
    gains = parsed.get("gains", {})
    effective["gains_all_zero_p_d_i"] = all(
        float(g.get("p", 0.0)) == 0.0 and float(g.get("d", 0.0)) == 0.0
        and float(g.get("i", 0.0)) == 0.0
        for g in gains.values() if isinstance(g, dict)) if gains else None
    effective["constraints"] = parsed.get("constraints", "<ABSENT>")
    # controller_state publication: JTC 4.40.1 has no state publish-rate
    # parameter, so controller_state is published once per update() call.
    effective["state_publish_rate_parameter_present"] = any(
        "publish_rate" in k for k in parsed)
    return dict(dump_returncode=dump["returncode"], effective=effective,
                dump_path=str(evidence / "arm_controller_params.yaml"))


def check_controllers_active() -> dict:
    res = bash("source /opt/ros/jazzy/setup.bash && "
               f"source {C.REPO.parents[1]}/install/setup.bash && "
               "ros2 control list_controllers", timeout=60)
    text = res["stdout"]
    return dict(raw=text.strip().splitlines(),
                arm_active=bool(
                    [ln for ln in text.splitlines()
                     if ln.split()[:1] == [C.ARM_CONTROLLER] and "active" in ln]),
                gripper_active=bool(
                    [ln for ln in text.splitlines()
                     if ln.split()[:1] == [C.GRIPPER_CONTROLLER] and "active" in ln]))


COMPETING_PROCESS_NAMES = ("move_group", "m3_grasp", "dynamic_obstacle_scene_node",
                           "moveit", "ros2 action send_goal")


def check_command_producers() -> dict:
    info = bash("source /opt/ros/jazzy/setup.bash && "
                f"source {C.REPO.parents[1]}/install/setup.bash && "
                f"ros2 topic info -v {C.TOPIC_COMMAND}", timeout=60)
    text = info["stdout"]
    pub_count = None
    for line in text.splitlines():
        if line.startswith("Publisher count:"):
            pub_count = int(line.split(":")[1])
    census = subprocess.run(["ps", "-eo", "pid,cmd"], capture_output=True, text=True).stdout
    competing = [ln for ln in census.splitlines()
                 if any(n in ln for n in COMPETING_PROCESS_NAMES) and "grep" not in ln
                 and "cs03_" not in ln]
    return dict(topic=C.TOPIC_COMMAND, publisher_count=pub_count,
                no_other_publisher=(pub_count == 0),
                competing_processes=competing,
                no_competing_processes=(not competing),
                topic_info=text.strip().splitlines())


# --------------------------------------------------------------------------
# 5-7. Live topic / field / clock verification
# --------------------------------------------------------------------------

class PreflightNode(Node):
    def __init__(self):
        super().__init__("cs03_preflight")
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.cs: list[tuple[float, JointTrajectoryControllerState]] = []
        self.js: list[tuple[float, JointState]] = []
        self.clk: list[tuple[float, float]] = []
        self.create_subscription(JointTrajectoryControllerState, C.TOPIC_CONTROLLER_STATE,
                                 lambda m: self.cs.append((time.monotonic(), m)), qos)
        self.create_subscription(JointState, C.TOPIC_JOINT_STATES,
                                 lambda m: self.js.append((time.monotonic(), m)), qos)
        self.create_subscription(
            Clock, C.TOPIC_CLOCK,
            lambda m: self.clk.append(
                (time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)),
            QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST))
        self.pub = self.create_publisher(
            JointTrajectory, C.TOPIC_COMMAND,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def collect(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def publish_chunk(self, chunk: C.Chunk):
        msg = JointTrajectory()
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.joint_names = list(C.ARM_JOINTS)
        for pt in chunk.points:
            p = JointTrajectoryPoint()
            p.positions = list(pt.positions)
            p.velocities = list(pt.velocities)
            p.time_from_start.sec = int(pt.time_from_start_s)
            p.time_from_start.nanosec = int(round((pt.time_from_start_s % 1.0) * 1e9))
            msg.points.append(p)
        self.pub.publish(msg)

    def latest_positions(self) -> list[float] | None:
        for _, m in reversed(self.js):
            idx = {n: i for i, n in enumerate(m.name)}
            if all(j in idx for j in C.ARM_JOINTS):
                return [float(m.position[idx[j]]) for j in C.ARM_JOINTS]
        return None

    def pad_heights(self) -> dict:
        out = {}
        for link in PAD_LINKS:
            try:
                tr = self.tf_buffer.lookup_transform(
                    WORLD_FRAME, link, rclpy.time.Time(), timeout=Duration(seconds=0.2))
                out[link] = float(tr.transform.translation.z)
            except Exception as exc:
                out[link] = f"LOOKUP_FAILED: {exc}"
        return out


def field_population(msg: JointTrajectoryControllerState) -> dict:
    def descr(vec):
        return dict(length=len(vec), empty=(len(vec) == 0))
    return dict(
        joint_names=list(msg.joint_names),
        joint_names_match_expected=(list(msg.joint_names) == C.ARM_JOINTS),
        reference=dict(positions=descr(msg.reference.positions),
                       velocities=descr(msg.reference.velocities),
                       accelerations=descr(msg.reference.accelerations),
                       effort=descr(msg.reference.effort)),
        feedback=dict(positions=descr(msg.feedback.positions),
                      velocities=descr(msg.feedback.velocities),
                      accelerations=descr(msg.feedback.accelerations),
                      effort=descr(msg.feedback.effort)),
        error=dict(positions=descr(msg.error.positions),
                   velocities=descr(msg.error.velocities),
                   accelerations=descr(msg.error.accelerations)),
        output=dict(positions=descr(msg.output.positions),
                    velocities=descr(msg.output.velocities),
                    accelerations=descr(msg.output.accelerations),
                    effort=descr(msg.output.effort)),
        speed_scaling_factor=float(msg.speed_scaling_factor),
    )


def rate_stats(stamps: list[float]) -> dict:
    if len(stamps) < 3:
        return dict(samples=len(stamps), note="insufficient samples")
    gaps = [stamps[i] - stamps[i - 1] for i in range(1, len(stamps))]
    gaps_sorted = sorted(gaps)
    return dict(samples=len(stamps), span_s=stamps[-1] - stamps[0],
                mean_rate_hz=(len(stamps) - 1) / (stamps[-1] - stamps[0]),
                gap_min_s=gaps_sorted[0], gap_median_s=gaps_sorted[len(gaps_sorted) // 2],
                gap_max_s=gaps_sorted[-1],
                gaps_over_2x_period=sum(1 for g in gaps if g > 2 * C.CONTROL_PERIOD_S))


def sim_stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def check_live(node: PreflightNode) -> dict:
    node.collect(3.0)
    if not node.cs:
        raise RuntimeError(f"no messages on {C.TOPIC_CONTROLLER_STATE}")
    if not node.js:
        raise RuntimeError(f"no messages on {C.TOPIC_JOINT_STATES}")
    cs_sim = [sim_stamp(m.header) for _, m in node.cs]
    js_sim = [sim_stamp(m.header) for _, m in node.js]
    clock_vals = [v for _, v in node.clk]
    js_names = list(node.js[-1][1].name)
    return dict(
        controller_state=dict(rate=rate_stats(cs_sim),
                              fields=field_population(node.cs[-1][1])),
        joint_states=dict(rate=rate_stats(js_sim), names=js_names,
                          arm_joints_present=all(j in js_names for j in C.ARM_JOINTS),
                          has_velocity=(len(node.js[-1][1].velocity) > 0),
                          has_effort=(len(node.js[-1][1].effort) > 0)),
        clock=dict(samples=len(clock_vals),
                   first=clock_vals[0] if clock_vals else None,
                   last=clock_vals[-1] if clock_vals else None,
                   monotonic_nondecreasing=all(
                       clock_vals[i] >= clock_vals[i - 1] for i in range(1, len(clock_vals))),
                   progressed=(len(clock_vals) >= 2 and clock_vals[-1] > clock_vals[0])),
        sim_time_vs_wall=dict(
            controller_state_sim_span_s=cs_sim[-1] - cs_sim[0],
            controller_state_wall_span_s=node.cs[-1][0] - node.cs[0][0],
            real_time_factor_estimate=((cs_sim[-1] - cs_sim[0])
                                       / max(node.cs[-1][0] - node.cs[0][0], 1e-9))),
    )


# --------------------------------------------------------------------------
# 8. Bounded-motion clearance sweep
# --------------------------------------------------------------------------

def settle(node: PreflightNode, target: list[float], timeout_s: float) -> dict:
    """Measured settle, not a fixed sleep: position within tolerance of target
    AND |velocity| within tolerance, continuously for SETTLE_HOLD_S."""
    start = time.monotonic()
    hold_from = None
    last = None
    while time.monotonic() - start < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.01)
        if not node.js:
            continue
        m = node.js[-1][1]
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in C.ARM_JOINTS):
            continue
        pos = [float(m.position[idx[j]]) for j in C.ARM_JOINTS]
        vel = ([float(m.velocity[idx[j]]) for j in C.ARM_JOINTS]
               if len(m.velocity) == len(m.name) else [0.0] * len(C.ARM_JOINTS))
        perr = max(abs(pos[i] - target[i]) for i in range(len(target)))
        vmax = max(abs(v) for v in vel)
        last = dict(max_pos_err_rad=perr, max_abs_vel_rad_s=vmax)
        if perr <= C.SETTLE_POS_TOL_RAD and vmax <= C.SETTLE_VEL_TOL_RAD_S:
            hold_from = hold_from or time.monotonic()
            if time.monotonic() - hold_from >= C.SETTLE_HOLD_S:
                return dict(settled=True, elapsed_s=time.monotonic() - start, **last)
        else:
            hold_from = None
    return dict(settled=False, elapsed_s=time.monotonic() - start, **(last or {}))


def clearance_sweep(node: PreflightNode, p0: list[float]) -> dict:
    """Drive P0 -> P0+DELTA -> P0 with a slow single-message trajectory and
    sample gripper-pad height throughout.

    This is the collision-free evidence for the frozen envelope. It runs at
    1/4 of the experiment's speed (24 s instead of 6 s) so that the measured
    minimum is a property of the geometry, not of any dynamic lag.
    """
    n = len(p0)
    start = node.latest_positions()
    if start is None:
        raise RuntimeError("no /joint_states sample with all arm joints")
    home = settle(node, p0, C.SETTLE_TIMEOUT_S)
    if not home["settled"]:
        # Command home explicitly, then settle again.
        node.publish_chunk(C.home_chunk(p0, start))
        home = settle(node, p0, C.SETTLE_TIMEOUT_S + C.HOME_DURATION_S)
    if not home["settled"]:
        raise RuntimeError(f"could not reach P0 before sweep: {home}")

    sweep_T = 4.0 * C.MOTION_T_S
    dt = 0.05
    pts = []
    n_pts = int(round(sweep_T / dt))
    for j in range(1, n_pts + 1):
        tfs = j * dt
        # Triangle in s: out over the first half, back over the second.
        half = sweep_T / 2.0
        if tfs <= half:
            s, d1, _, _ = C.quintic_s(tfs / half)
            d1 = d1 / half
        else:
            s, d1, _, _ = C.quintic_s((sweep_T - tfs) / half)
            d1 = -d1 / half
        pts.append(C.ChunkPoint(
            time_from_start_s=tfs,
            positions=[p0[i] + C.DELTA[i] * s for i in range(n)],
            velocities=[C.DELTA[i] * d1 for i in range(n)]))
    pts[-1].velocities = [0.0] * n
    sweep = C.Chunk(index=-2, condition="SWEEP", nominal_offset_s=0.0, points=pts,
                    pos_offset_applied=[0.0] * n, vel_offset_applied=[0.0] * n)

    samples = []
    node.publish_chunk(sweep)
    t_end = time.monotonic() + sweep_T + 3.0
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.01)
        heights = node.pad_heights()
        pos = node.latest_positions()
        if pos is not None and all(isinstance(v, float) for v in heights.values()):
            samples.append(dict(wall=time.monotonic(), positions=pos, **heights))
        time.sleep(0.04)

    numeric = [s for s in samples if all(isinstance(s.get(l), float) for l in PAD_LINKS)]
    if not numeric:
        return dict(ok=False, reason="no usable TF samples for pad links",
                    samples=len(samples))
    min_pad_z = min(min(s[l] for l in PAD_LINKS) for s in numeric)
    clearance = min_pad_z - C.TABLE_SURFACE_Z_M
    pos_min = [min(s["positions"][i] for s in numeric) for i in range(n)]
    pos_max = [max(s["positions"][i] for s in numeric) for i in range(n)]
    back = settle(node, p0, C.SETTLE_TIMEOUT_S)
    return dict(ok=clearance >= C.MIN_PAD_CLEARANCE_M,
                samples=len(numeric), sweep_duration_s=sweep_T,
                table_surface_z_m=C.TABLE_SURFACE_Z_M,
                min_pad_z_m=min_pad_z, min_clearance_m=clearance,
                required_min_clearance_m=C.MIN_PAD_CLEARANCE_M,
                measured_position_min=pos_min, measured_position_max=pos_max,
                returned_to_p0=back)


# --------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--evidence", default=None)
    ap.add_argument("--no-sweep", action="store_true")
    ap.add_argument("--no-build", action="store_true")
    args = ap.parse_args()

    evidence = Path(args.evidence) if args.evidence else C.evidence_root("preflight")
    evidence.mkdir(parents=True, exist_ok=True)
    print(f"CS0.3 preflight evidence: {evidence}", flush=True)

    report: dict = dict(stage="CS0.3", step="preflight",
                        started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
    report["repo"] = check_repo()
    print(f"  repo: branch={report['repo']['branch']} "
          f"baseline_ancestor={report['repo']['baseline_is_ancestor_of_head']} "
          f"(+{report['repo']['commits_since_baseline']} commit(s)) "
          f"prod_unchanged={report['repo']['production_code_unchanged_vs_baseline']} "
          f"hist_untracked_ok={report['repo']['historical_untracked_present_on_disk']}",
          flush=True)
    if report["repo"]["changed_vs_baseline_outside_cs03"]:
        print(f"    [STOP] changed outside CS0.3 paths: "
              f"{report['repo']['changed_vs_baseline_outside_cs03']}", flush=True)
    if not args.no_build:
        report["build"] = check_build()
        print(f"  build: ok={report['build']['ok']}", flush=True)
    report["controller_install"] = check_controller_install()
    print(f"  jtc version: {report['controller_install']['jtc_version']}", flush=True)
    report["effective_params"] = check_effective_params(evidence)
    eff = report["effective_params"]["effective"]
    print(f"  effective: interpolation={eff['interpolation_method']} "
          f"open_loop={eff['open_loop_control']} "
          f"interp_from_desired={eff['interpolate_from_desired_state']} "
          f"cmd_if={eff['command_interfaces']} state_if={eff['state_interfaces']}",
          flush=True)
    report["controllers"] = check_controllers_active()
    report["command_producers"] = check_command_producers()
    print(f"  producers on {C.TOPIC_COMMAND}: "
          f"{report['command_producers']['publisher_count']}; "
          f"competing processes: {len(report['command_producers']['competing_processes'])}",
          flush=True)

    rclpy.init()
    node = PreflightNode()
    try:
        p0 = C.load_p0()
        report["posture"] = dict(
            p0=p0, delta=C.DELTA, motion_T_s=C.MOTION_T_S,
            envelope_bounds=C.envelope_bounds(p0),
            reference_peaks=C.reference_peaks())
        report["live"] = check_live(node)
        cs_fields = report["live"]["controller_state"]["fields"]
        print("  controller_state field population:", flush=True)
        for grp in ("reference", "feedback", "error", "output"):
            desc = ", ".join(f"{k}={'EMPTY' if v['empty'] else v['length']}"
                             for k, v in cs_fields[grp].items())
            print(f"    {grp}: {desc}", flush=True)
        print(f"  clock progressed={report['live']['clock']['progressed']} "
              f"rtf~{report['live']['sim_time_vs_wall']['real_time_factor_estimate']:.3f}",
              flush=True)
        if not args.no_sweep:
            print("  clearance sweep (24 s, 1/4 experiment speed)...", flush=True)
            report["clearance_sweep"] = clearance_sweep(node, p0)
            cl = report["clearance_sweep"]
            print(f"    min pad z = {cl.get('min_pad_z_m')} m "
                  f"-> clearance {cl.get('min_clearance_m')} m "
                  f"(required >= {C.MIN_PAD_CLEARANCE_M}) ok={cl.get('ok')}", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    gates = {
        "branch_is_feature_chunk_safety": report["repo"]["branch_ok"],
        "baseline_is_ancestor_of_head": report["repo"]["baseline_is_ancestor_of_head"],
        "production_code_unchanged_vs_baseline":
            report["repo"]["production_code_unchanged_vs_baseline"],
        "no_unexpected_untracked_outside_cs03":
            not report["repo"]["untracked_outside_cs03_unexpected"],
        "historical_untracked_scripts_present": report["repo"]["historical_untracked_present_on_disk"],
        "historical_untracked_scripts_still_untracked":
            report["repo"]["historical_untracked_still_untracked"],
        "build_ok": report.get("build", {}).get("ok", None),
        "arm_controller_active": report["controllers"]["arm_active"],
        "no_other_command_publisher": report["command_producers"]["no_other_publisher"],
        "no_competing_moveit_or_m3_process": report["command_producers"]["no_competing_processes"],
        "controller_state_joint_names_match": report["live"]["controller_state"]["fields"]["joint_names_match_expected"],
        "joint_states_has_velocity": report["live"]["joint_states"]["has_velocity"],
        "clock_progressing": report["live"]["clock"]["progressed"],
        "clearance_ok": report.get("clearance_sweep", {}).get("ok", None),
    }
    report["gates"] = gates
    hard_fail = [k for k, v in gates.items() if v is False]
    report["verdict"] = "PASS" if not hard_fail else "FAIL"
    report["failed_gates"] = hard_fail
    C.save_json(evidence / "preflight_report.json", report)
    print(f"\nPreflight verdict: {report['verdict']}"
          + (f"  failed: {hard_fail}" if hard_fail else ""), flush=True)
    print(f"Report: {evidence / 'preflight_report.json'}", flush=True)
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
