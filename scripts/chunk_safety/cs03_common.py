#!/usr/bin/env python3
"""CS0.3 — Controller Seam Response Qualification: shared definitions.

CHARACTERIZATION ONLY. Nothing in scripts/chunk_safety/ implements smoothing,
safety zones, ACT, or any controller-architecture change, and nothing here
writes to production code, production config, or validated constants. The
only runtime interaction with the robot is publishing
trajectory_msgs/JointTrajectory on /arm_controller/joint_trajectory and
reading /arm_controller/controller_state, /joint_states and /clock.

Every numeric constant in this module is the one frozen in
docs/chunk_safety/CS03_EXPERIMENT_CONTRACT.md. If you change one here,
the contract is no longer the contract -- change both, deliberately, and
say so.

WHY THE CHUNK TAIL VELOCITY IS ZERO
    JointTrajectoryController 4.40.1 runs with
    allow_nonzero_velocity_at_trajectory_end = false (the default; see the
    effective-parameter dump in the preflight evidence). Its
    validate_trajectory_msg() REJECTS any trajectory whose final point has
    |velocity| > float epsilon. A mid-motion chunk sampled straight off a
    moving reference therefore cannot be accepted at all. Changing that
    parameter would mean editing production controllers.yaml, which CS0.3
    is not permitted to do, so every chunk instead carries an explicit
    zero-velocity stop tail. For every chunk except the last, that tail
    lies entirely beyond the point at which the chunk is replaced, so it
    cannot influence any seam metric; for the last chunk the reference is
    genuinely at rest there anyway.

WHY header.stamp IS ZERO
    Trajectory::update() copies header.stamp verbatim, and Trajectory::sample()
    resolves a zero stamp to the time of the FIRST sample() call
    (ros2_controllers 4.40.1, trajectory.cpp). A zero stamp is therefore the
    controller's own documented "start now" mode and is what a streaming
    chunk producer would use. The cost is that publish jitter becomes
    trajectory-time-base jitter, so the publisher records both a sim-time and
    a monotonic-wall-clock stamp for every message it sends and the analysis
    reports the resulting jitter rather than assuming a perfect 1.0 s grid.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO / "config"

# --------------------------------------------------------------------------
# Topics, joints, interfaces -- all verified live in preflight, not assumed.
# --------------------------------------------------------------------------

ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

TOPIC_COMMAND = "/arm_controller/joint_trajectory"
TOPIC_CONTROLLER_STATE = "/arm_controller/controller_state"
TOPIC_JOINT_STATES = "/joint_states"
TOPIC_CLOCK = "/clock"

ARM_CONTROLLER = "arm_controller"
GRIPPER_CONTROLLER = "parallel_jaw_gripper_controller"
CONTROLLER_UPDATE_RATE_HZ = 500.0
CONTROL_PERIOD_S = 1.0 / CONTROLLER_UPDATE_RATE_HZ

# --------------------------------------------------------------------------
# Posture and bounded motion envelope (contract section 2).
# --------------------------------------------------------------------------

# P0 is read from config/scene.yaml rather than hardcoded: scene.yaml is this
# project's single source of truth for postures, and milestones.m1
# .goal_positions is the posture the sim already spawns into and that every
# M1/M2/M3 run has used. Collision-free-ness of P0 is therefore inherited from
# validated history, not asserted fresh here; the bounded envelope around it is
# what preflight measures.
def load_p0() -> list[float]:
    scene = yaml.safe_load((CONFIG_DIR / "scene.yaml").read_text())
    p0 = scene["milestones"]["m1"]["goal_positions"]
    if len(p0) != len(ARM_JOINTS):
        raise RuntimeError(
            f"scene.yaml milestones.m1.goal_positions has {len(p0)} entries, "
            f"expected {len(ARM_JOINTS)}"
        )
    return [float(v) for v in p0]


# Bounded joint displacement of the reference motion, radians, per ARM_JOINTS
# order. Signs chosen to move the wrist AWAY from the table surface; the
# resulting minimum gripper-pad clearance over the whole envelope is MEASURED
# in preflight (cs03_preflight.py, clearance_sweep) and recorded in the
# contract, not assumed.
DELTA = [0.30, -0.20, 0.25, -0.20, 0.15, 0.35]

# Reference motion duration, seconds.
MOTION_T_S = 6.0

# --------------------------------------------------------------------------
# Chunking (contract section 2).
# --------------------------------------------------------------------------

CHUNK_PERIOD_S = 1.0      # nominal wall/sim interval between chunk publications
CHUNK_HORIZON_S = 2.0     # how far ahead each chunk is populated
CHUNK_SAMPLE_DT_S = 0.05  # spacing of points inside a chunk
N_CHUNKS = 6              # k = 0..5 -> 5 replacement seams per chunked run
SEAM_COUNT = N_CHUNKS - 1

# Perturbation magnitudes. Applied to odd-indexed chunks only, so the
# commanded path alternates about the reference and every seam carries a
# disagreement of exactly this magnitude without the motion drifting.
EPS_POS_RAD = 0.010       # A2, A4
EPS_VEL_RAD_S = 0.050     # A3, A4

CONDITIONS = ("A0", "A1", "A2", "A3", "A4")
CONDITION_DESC = {
    "A0": "uninterrupted reference trajectory (one message, no replacement)",
    "A1": "consistent overlapping chunks (exact resampling of the reference)",
    "A2": "position disagreement at every seam",
    "A3": "velocity disagreement at every seam",
    "A4": "combined position and velocity disagreement at every seam",
}

# --------------------------------------------------------------------------
# Homing / settle (contract section 2: identical starting conditions).
# --------------------------------------------------------------------------

HOME_DURATION_S = 3.0
HOME_SAMPLE_DT_S = 0.05
SETTLE_POS_TOL_RAD = 1.0e-3
SETTLE_VEL_TOL_RAD_S = 1.0e-3
SETTLE_HOLD_S = 0.5
SETTLE_TIMEOUT_S = 15.0
QUIESCENT_SAMPLE_S = 0.5   # quiescent window recorded before each run, for the
                           # measured-velocity noise floor

# --------------------------------------------------------------------------
# Thresholds (contract section 2).
# --------------------------------------------------------------------------

# Abort below the controller's own 0.20 rad per-joint trajectory constraint so
# that this harness, not the controller, is the thing that stops a bad run.
ABORT_TRACKING_ERR_RAD = 0.15
CONTROLLER_TRAJECTORY_CONSTRAINT_RAD = 0.20
CONTROLLER_GOAL_CONSTRAINT_RAD = 0.01

# Joint position/velocity envelope guards. UR5e revolute limits are +-2*pi
# position and pi rad/s velocity (ur5e_robotiq_moveit_config/config/
# joint_limits.yaml); these are the far tighter experiment-local bounds.
ENVELOPE_MARGIN_RAD = 0.05
LIMIT_POS_RAD = 2.0 * math.pi
LIMIT_VEL_RAD_S = math.pi

# Pad clearance floor above the table surface, metres. scene.yaml puts the
# table top at surface_z = 0.75 and the arm base at the same height.
TABLE_SURFACE_Z_M = 0.75
MIN_PAD_CLEARANCE_M = 0.10

# Data validity.
MIN_SAMPLE_COVERAGE = 0.95        # fraction of expected 500 Hz samples present
MAX_SIM_TIME_GAP_S = 0.010        # largest tolerated controller_state sim gap
MAX_PUBLISH_JITTER_S = 0.050      # |actual - nominal| per chunk publication
VALID_REPS_REQUIRED = 3
MAX_ATTEMPTS_PER_CONDITION = 4    # 3 planned + at most 1 recorded replacement

# Seam analysis windows, seconds relative to the detected seam time.
SEAM_WINDOW_PRE_S = 0.020
SEAM_WINDOW_POST_S = 0.080
# The blend window the controller actually interpolates across is
# [arrival, arrival + CHUNK_SAMPLE_DT_S]; SEAM_WINDOW_* brackets it.
BLEND_WINDOW_S = CHUNK_SAMPLE_DT_S

RUN_TRAILING_S = 1.5   # recording continues this long past the last chunk


# --------------------------------------------------------------------------
# Reference motion
# --------------------------------------------------------------------------

def quintic_s(tau: float) -> tuple[float, float, float, float]:
    """Minimum-jerk-style quintic blend and its first three derivatives.

    s(0)=0, s(1)=1, s'=s''=0 at both ends, so the uninterrupted reference has
    no acceleration step at start or end and any acceleration step found in the
    data is attributable to the controller or to a seam, not to the reference.

    Returns (s, ds/dtau, d2s/dtau2, d3s/dtau3).
    """
    if tau <= 0.0:
        return 0.0, 0.0, 0.0, 0.0
    if tau >= 1.0:
        return 1.0, 0.0, 0.0, 0.0
    s = 10.0 * tau ** 3 - 15.0 * tau ** 4 + 6.0 * tau ** 5
    d1 = 30.0 * tau ** 2 - 60.0 * tau ** 3 + 30.0 * tau ** 4
    d2 = 60.0 * tau - 180.0 * tau ** 2 + 120.0 * tau ** 3
    d3 = 60.0 - 360.0 * tau + 360.0 * tau ** 2
    return s, d1, d2, d3


def reference_state(t: float, p0: list[float]) -> tuple[list[float], list[float], list[float]]:
    """Reference position, velocity and acceleration at motion time t."""
    tau = t / MOTION_T_S
    s, d1, d2, _ = quintic_s(tau)
    pos = [p0[i] + DELTA[i] * s for i in range(len(p0))]
    vel = [DELTA[i] * d1 / MOTION_T_S for i in range(len(p0))]
    acc = [DELTA[i] * d2 / (MOTION_T_S ** 2) for i in range(len(p0))]
    return pos, vel, acc


def reference_peaks() -> dict:
    """Analytic peak |velocity|, |acceleration| and |jerk| of the reference."""
    # max|s'| = 1.875, max|s''| = 10/sqrt(3) ~ 5.7735 (at tau = 1/2 -+ ...),
    # max|s'''| = 60 (at tau = 0 and 1).
    return dict(
        peak_abs_vel_rad_s=[abs(d) * 1.875 / MOTION_T_S for d in DELTA],
        peak_abs_acc_rad_s2=[abs(d) * (10.0 / math.sqrt(3.0)) / MOTION_T_S ** 2 for d in DELTA],
        peak_abs_jerk_rad_s3=[abs(d) * 60.0 / MOTION_T_S ** 3 for d in DELTA],
    )


# --------------------------------------------------------------------------
# Chunk construction
# --------------------------------------------------------------------------

@dataclass
class ChunkPoint:
    time_from_start_s: float
    positions: list[float]
    velocities: list[float]


@dataclass
class Chunk:
    index: int
    condition: str
    nominal_offset_s: float          # nominal motion time at which it is sent
    points: list[ChunkPoint] = field(default_factory=list)
    pos_offset_applied: list[float] = field(default_factory=list)
    vel_offset_applied: list[float] = field(default_factory=list)


def _perturbation(condition: str, k: int, n_joints: int) -> tuple[list[float], list[float]]:
    """Position and velocity offsets for chunk k under `condition`.

    Odd chunks carry the offset, even chunks do not, so the commanded path
    alternates about the reference: every seam carries a disagreement of
    exactly EPS_* and the motion does not drift away from the reference.
    Chunk 0 is always unperturbed, so every condition starts identically.
    """
    zero = [0.0] * n_joints
    if condition in ("A0", "A1") or k % 2 == 0:
        return list(zero), list(zero)
    pos = [EPS_POS_RAD] * n_joints if condition in ("A2", "A4") else list(zero)
    vel = [EPS_VEL_RAD_S] * n_joints if condition in ("A3", "A4") else list(zero)
    return pos, vel


def build_chunk(condition: str, k: int, p0: list[float]) -> Chunk:
    """Build chunk k of `condition`.

    Chunk k is the reference sampled over motion time
    (t_k + CHUNK_SAMPLE_DT_S) .. (t_k + horizon), expressed as time_from_start
    relative to the chunk's own arrival, where t_k = k * CHUNK_PERIOD_S.

    The first point sits one CHUNK_SAMPLE_DT_S ahead of arrival, so the
    controller has a 50 ms window in which to blend from its last commanded
    state to the chunk's first point. That window is the seam under test; at
    500 Hz it is resolved by 25 control cycles.

    A0 is the degenerate case: one chunk, horizon = the whole motion.
    """
    n = len(p0)
    horizon = MOTION_T_S if condition == "A0" else CHUNK_HORIZON_S
    t_k = 0.0 if condition == "A0" else k * CHUNK_PERIOD_S
    pos_off, vel_off = _perturbation(condition, k, n)

    n_points = int(round(horizon / CHUNK_SAMPLE_DT_S))
    points: list[ChunkPoint] = []
    for j in range(1, n_points + 1):
        tfs = j * CHUNK_SAMPLE_DT_S
        pos, vel, _ = reference_state(t_k + tfs, p0)
        points.append(ChunkPoint(
            time_from_start_s=tfs,
            positions=[pos[i] + pos_off[i] for i in range(n)],
            velocities=[vel[i] + vel_off[i] for i in range(n)],
        ))

    # Mandatory zero-velocity stop tail -- see module docstring. The tail
    # replaces only the LAST point's velocity; its position is untouched, so
    # the commanded geometric path is unchanged.
    points[-1].velocities = [0.0] * n
    return Chunk(index=k, condition=condition, nominal_offset_s=t_k, points=points,
                 pos_offset_applied=pos_off, vel_offset_applied=vel_off)


def build_plan(condition: str, p0: list[float]) -> list[Chunk]:
    n_chunks = 1 if condition == "A0" else N_CHUNKS
    return [build_chunk(condition, k, p0) for k in range(n_chunks)]


def home_chunk(p0: list[float], start: list[float]) -> Chunk:
    """A single-message quintic move from `start` to p0, zero velocity at both
    ends. Used to force identical starting conditions before every run."""
    n = len(p0)
    n_points = int(round(HOME_DURATION_S / HOME_SAMPLE_DT_S))
    points = []
    for j in range(1, n_points + 1):
        tfs = j * HOME_SAMPLE_DT_S
        s, d1, _, _ = quintic_s(tfs / HOME_DURATION_S)
        points.append(ChunkPoint(
            time_from_start_s=tfs,
            positions=[start[i] + (p0[i] - start[i]) * s for i in range(n)],
            velocities=[(p0[i] - start[i]) * d1 / HOME_DURATION_S for i in range(n)],
        ))
    points[-1].velocities = [0.0] * n
    return Chunk(index=-1, condition="HOME", nominal_offset_s=0.0, points=points,
                 pos_offset_applied=[0.0] * n, vel_offset_applied=[0.0] * n)


# --------------------------------------------------------------------------
# Envelope guard
# --------------------------------------------------------------------------

def envelope_bounds(p0: list[float]) -> list[tuple[float, float]]:
    """Per-joint [min, max] commanded position the frozen plan may ever ask
    for, including the largest perturbation. Checked before anything is
    published."""
    bounds = []
    for i, d in enumerate(DELTA):
        lo = min(p0[i], p0[i] + d) - EPS_POS_RAD - ENVELOPE_MARGIN_RAD
        hi = max(p0[i], p0[i] + d) + EPS_POS_RAD + ENVELOPE_MARGIN_RAD
        bounds.append((lo, hi))
    return bounds


def assert_plan_within_envelope(plan: list[Chunk], p0: list[float]) -> dict:
    """Refuse to publish a plan that leaves the frozen envelope or the robot's
    own joint limits. Returns the observed extremes for the record."""
    bounds = envelope_bounds(p0)
    n = len(p0)
    obs_lo = [math.inf] * n
    obs_hi = [-math.inf] * n
    obs_vel = [0.0] * n
    for chunk in plan:
        for pt in chunk.points:
            for i in range(n):
                obs_lo[i] = min(obs_lo[i], pt.positions[i])
                obs_hi[i] = max(obs_hi[i], pt.positions[i])
                obs_vel[i] = max(obs_vel[i], abs(pt.velocities[i]))
    violations = []
    for i in range(n):
        lo, hi = bounds[i]
        if obs_lo[i] < lo or obs_hi[i] > hi:
            violations.append(
                f"{ARM_JOINTS[i]}: commanded [{obs_lo[i]:.6f},{obs_hi[i]:.6f}] "
                f"outside frozen envelope [{lo:.6f},{hi:.6f}]")
        if abs(obs_lo[i]) > LIMIT_POS_RAD or abs(obs_hi[i]) > LIMIT_POS_RAD:
            violations.append(f"{ARM_JOINTS[i]}: commanded position beyond +-2pi")
        if obs_vel[i] > LIMIT_VEL_RAD_S:
            violations.append(f"{ARM_JOINTS[i]}: commanded velocity beyond pi rad/s")
    if violations:
        raise RuntimeError("ENVELOPE VIOLATION, nothing published:\n  " + "\n  ".join(violations))
    return dict(frozen_bounds=bounds, commanded_min=obs_lo, commanded_max=obs_hi,
                commanded_abs_vel_max=obs_vel)


# --------------------------------------------------------------------------
# Numerical differentiation -- documented, shared by every condition.
# --------------------------------------------------------------------------

def central_diff(t: list[float], y: list[float]) -> list[float]:
    """Non-uniform three-point central difference, first derivative.

    d[i] = (y[i+1]-y[i]) * h0/(h1*(h0+h1))
         + (y[i]-y[i-1]) * h1/(h0*(h0+h1))
    with h0 = t[i]-t[i-1], h1 = t[i+1]-t[i]. This is the exact derivative at
    t[i] of the quadratic through the three points, so it is second-order
    accurate on a non-uniform grid and reduces to the textbook
    (y[i+1]-y[i-1])/(2h) when h0 == h1. Endpoints use the one-sided first-order
    difference. A sample whose neighbour has a zero time step yields NaN rather
    than a fabricated value.

    Applied across a discontinuity this estimator does NOT report a physical
    derivative: its magnitude scales as 1/dt. It is reported as a
    discontinuity indicator alongside the dt-independent consecutive-sample
    step magnitudes from `step_magnitudes`, which is the primitive measure.
    """
    n = len(y)
    if n != len(t):
        raise ValueError("t and y length mismatch")
    if n == 0:
        return []
    if n == 1:
        return [float("nan")]
    out = [float("nan")] * n
    for i in range(n):
        if i == 0:
            h = t[1] - t[0]
            out[i] = (y[1] - y[0]) / h if h > 0 else float("nan")
        elif i == n - 1:
            h = t[-1] - t[-2]
            out[i] = (y[-1] - y[-2]) / h if h > 0 else float("nan")
        else:
            h0 = t[i] - t[i - 1]
            h1 = t[i + 1] - t[i]
            if h0 <= 0 or h1 <= 0:
                out[i] = float("nan")
            else:
                out[i] = ((y[i + 1] - y[i]) * h0 / (h1 * (h0 + h1))
                          + (y[i] - y[i - 1]) * h1 / (h0 * (h0 + h1)))
    return out


def step_magnitudes(y: list[float]) -> list[float]:
    """|y[i] - y[i-1]| for i >= 1, with NaN at index 0.

    Sampling-rate-independent discontinuity measure: at a true step in y this
    is the step height, and unlike a finite-difference derivative it does not
    blow up as the sampling interval shrinks.
    """
    out = [float("nan")]
    for i in range(1, len(y)):
        out.append(abs(y[i] - y[i - 1]))
    return out


def rms(values) -> float:
    vals = [v for v in values if v is not None and not _isnan(v)]
    if not vals:
        return float("nan")
    return math.sqrt(sum(v * v for v in vals) / len(vals))


def peak(values) -> float:
    vals = [abs(v) for v in values if v is not None and not _isnan(v)]
    return max(vals) if vals else float("nan")


def _isnan(v) -> bool:
    try:
        return math.isnan(v)
    except TypeError:
        return True


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------

def save_json(path: Path, value) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, default=str, allow_nan=True) + "\n")


def git_head() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(REPO), "rev-parse", "HEAD"], text=True).strip()
    except Exception as exc:                                  # pragma: no cover
        return f"UNKNOWN: {exc}"


def git_status_porcelain() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(REPO), "status", "--porcelain=v1"], text=True)
    except Exception as exc:                                  # pragma: no cover
        return f"UNKNOWN: {exc}"


def evidence_root(tag: str) -> Path:
    return REPO / "evidence" / f"cs03_{tag}_{time.strftime('%Y%m%d_%H%M%S')}"


def ros_env() -> dict:
    """Environment with the colcon overlay sourced, mirroring
    scripts/test_stage3c_c3.py's Session so that this harness resolves the same
    install tree as every other probe in this repo."""
    env = os.environ.copy()
    setup = (REPO.parent.parent / "install" / "setup.bash"
             if REPO.parent.name == "src" else REPO / "install" / "setup.bash")
    if setup.is_file() and "ur5e_robotiq_description" not in env.get("AMENT_PREFIX_PATH", ""):
        out = subprocess.check_output(["bash", "-c", f"source {setup} && env"], text=True)
        for line in out.splitlines():
            k, sep, v = line.partition("=")
            if sep:
                env[k] = v
    lib = str(REPO.parents[1] / "install/ur5e_robotiq_description/lib")
    for var in ("GZ_SIM_SYSTEM_PLUGIN_PATH", "LD_LIBRARY_PATH"):
        env[var] = lib + ":" + env.get(var, "")
    return env
