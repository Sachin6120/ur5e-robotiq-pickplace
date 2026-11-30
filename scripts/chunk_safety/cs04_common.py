#!/usr/bin/env python3
"""CS0.4 -- Streaming Execution Qualification: shared definitions.

CHARACTERIZATION ONLY. Nothing in scripts/chunk_safety/ implements smoothing,
safety zones, ACT, or any controller-architecture change, and nothing here
writes to production code, production config, or validated constants. The
only runtime interaction with the robot is publishing
trajectory_msgs/JointTrajectory on /arm_controller/joint_trajectory and
reading /arm_controller/controller_state, /joint_states and /clock.

RELATIONSHIP TO CS0.3
    This module IMPORTS cs03_common read-only and reuses its reviewed
    primitives verbatim -- the quintic reference shape, the derivative
    estimators, the topic/joint/controller constants, the settle tolerances,
    the evidence helpers. It redefines ONLY what CS0.4 sweeps. No CS0.3
    constant, function or file is modified: CS0.3's results are load-bearing
    evidence and its tooling is frozen.

    Where CS0.4 deliberately differs from CS0.3, the difference is named in
    a comment with the contract section that authorises it. Everything else
    is inherited on purpose, so the sweep is the only thing that changes.

WHAT CS0.4 SWEEPS (contract section 2.3)
    Two factors that CS0.3 held fixed, and that do different things:

      * chunk SAMPLE SPACING dt -> sets the BLEND WINDOW, so it sets the
        seam acceleration MAGNITUDE (predicted 1/dt^2, contract 6.2)
      * chunk PERIOD P          -> sets how OFTEN a seam occurs, so it sets
        the seam RATE and nothing else (predicted no magnitude effect)

    They are swept ORTHOGONALLY. The horizon is tied to the period as
    H = 2*P so that the fraction of a chunk consumed before replacement
    stays fixed at 50% across the period sweep -- otherwise a rate effect
    and an overlap-fraction effect could not be told apart.

WHY THE CHUNK TAIL VELOCITY IS ZERO
    Unchanged from CS0.3, and the reason is unchanged:
    JointTrajectoryController 4.40.1 runs with
    allow_nonzero_velocity_at_trajectory_end = false, and its
    validate_trajectory_msg() REJECTS any trajectory whose final point has
    |velocity| > float epsilon. A mid-motion chunk sampled straight off a
    moving reference therefore cannot be accepted at all. Changing that
    parameter would mean editing production controllers.yaml, which CS0.4
    is not permitted to do, so every chunk carries an explicit zero-velocity
    stop tail. Because H = 2*P, that tail always lies a full P beyond the
    replacement point, so it cannot influence any seam metric.

WHY header.stamp IS ZERO
    Unchanged from CS0.3: Trajectory::update() copies header.stamp verbatim
    and Trajectory::sample() resolves a zero stamp to the time of the FIRST
    sample() call, so a zero stamp is the controller's own documented
    "start now" mode and is what a streaming chunk producer would use. The
    cost is that publish jitter becomes trajectory-time-base jitter, so the
    publisher records both a sim-time and a monotonic-wall-clock stamp for
    every message and the analysis reports the realised jitter rather than
    assuming a perfect grid.

THE GUARD CS0.3 DID NOT NEED (contract section 6.3)
    CS0.3's envelope guard checks commanded POINT values. Every CS0.4
    commanded point also carries a reference velocity below 0.066 rad/s, so
    that guard would pass condition B3 without comment while the controller
    internally commands ~1.5 rad/s for 10 ms during the blend. The blend is
    a controller-internal transient that no check on the published points
    can see. predicted_blend_extremes() therefore reconstructs it from the
    same cubic the controller uses and refuses a plan whose predicted peak
    blend velocity exceeds BLEND_VEL_REFUSE_RAD_S.
"""

from __future__ import annotations

import csv
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_common as C3

# --------------------------------------------------------------------------
# Inherited verbatim from CS0.3. Named here so a reader can see exactly what
# CS0.4 did NOT change, and so cs04_* modules never have to reach past this
# module into CS0.3's namespace by accident.
# --------------------------------------------------------------------------

REPO = C3.REPO
ARM_JOINTS = C3.ARM_JOINTS
N = len(ARM_JOINTS)

TOPIC_COMMAND = C3.TOPIC_COMMAND
TOPIC_CONTROLLER_STATE = C3.TOPIC_CONTROLLER_STATE
TOPIC_JOINT_STATES = C3.TOPIC_JOINT_STATES
TOPIC_CLOCK = C3.TOPIC_CLOCK

ARM_CONTROLLER = C3.ARM_CONTROLLER
GRIPPER_CONTROLLER = C3.GRIPPER_CONTROLLER
CONTROLLER_UPDATE_RATE_HZ = C3.CONTROLLER_UPDATE_RATE_HZ
CONTROL_PERIOD_S = C3.CONTROL_PERIOD_S

# Posture, displacement and envelope: identical to CS0.3 (contract 2.1), so
# the collision-free envelope evidence is directly comparable and the sweep is
# the only thing that changes.
load_p0 = C3.load_p0
DELTA = list(C3.DELTA)

# Homing and settle: identical to CS0.3 (contract 2.6). Measured settle,
# never a fixed sleep.
HOME_DURATION_S = C3.HOME_DURATION_S
HOME_SAMPLE_DT_S = C3.HOME_SAMPLE_DT_S
SETTLE_POS_TOL_RAD = C3.SETTLE_POS_TOL_RAD
SETTLE_VEL_TOL_RAD_S = C3.SETTLE_VEL_TOL_RAD_S
SETTLE_HOLD_S = C3.SETTLE_HOLD_S
SETTLE_TIMEOUT_S = C3.SETTLE_TIMEOUT_S
QUIESCENT_SAMPLE_S = C3.QUIESCENT_SAMPLE_S

# Thresholds inherited unchanged (contract 7.1).
ABORT_TRACKING_ERR_RAD = C3.ABORT_TRACKING_ERR_RAD
CONTROLLER_TRAJECTORY_CONSTRAINT_RAD = C3.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD
CONTROLLER_GOAL_CONSTRAINT_RAD = C3.CONTROLLER_GOAL_CONSTRAINT_RAD
ENVELOPE_MARGIN_RAD = C3.ENVELOPE_MARGIN_RAD
LIMIT_POS_RAD = C3.LIMIT_POS_RAD
LIMIT_VEL_RAD_S = C3.LIMIT_VEL_RAD_S
TABLE_SURFACE_Z_M = C3.TABLE_SURFACE_Z_M
MIN_PAD_CLEARANCE_M = C3.MIN_PAD_CLEARANCE_M

# Validity gates inherited unchanged (contract 7.2).
MIN_SAMPLE_COVERAGE = C3.MIN_SAMPLE_COVERAGE
MAX_SIM_TIME_GAP_S = C3.MAX_SIM_TIME_GAP_S
VALID_REPS_REQUIRED = C3.VALID_REPS_REQUIRED
MAX_ATTEMPTS_PER_CONDITION = C3.MAX_ATTEMPTS_PER_CONDITION

# Seam analysis windows inherited unchanged (contract 4), so CS0.4 and CS0.3
# seam statistics are computed over the same bracket.
SEAM_WINDOW_PRE_S = C3.SEAM_WINDOW_PRE_S
SEAM_WINDOW_POST_S = C3.SEAM_WINDOW_POST_S

RUN_TRAILING_S = C3.RUN_TRAILING_S

# Estimators and helpers inherited verbatim (contract 5). One method, every
# condition, and the same method CS0.3 used, so the two milestones' numbers
# are comparable.
quintic_s = C3.quintic_s
central_diff = C3.central_diff
step_magnitudes = C3.step_magnitudes
rms = C3.rms
peak = C3.peak
save_json = C3.save_json
git_head = C3.git_head
git_status_porcelain = C3.git_status_porcelain
ros_env = C3.ros_env

# --------------------------------------------------------------------------
# What CS0.4 changes (contract 2.2, 2.4)
# --------------------------------------------------------------------------

# Reference motion duration. 10.0 s rather than CS0.3's 6.0 s: the same
# displacement over a longer time is MORE conservative in every derivative
# (peak |q_dot| 0.60x, |q_ddot| 0.36x, |q_dddot| 0.22x of CS0.3) while leaving
# room for up to 39 seams in one run. Section 6.1 of the contract shows the
# reference-velocity terms cancel out of the seam acceleration, so the slower
# reference does NOT change the predicted seam magnitudes.
MOTION_T_S = 10.0

# CS0.3's MEASURED median adoption latency over 60 seams (CS03_RESULTS.md
# section 4). It is recorded for comparison against what CS0.4 measures; it is
# NOT an input to the predicted blend duration -- see below.
CS03_MEASURED_ADOPTION_LATENCY_MEDIAN_S = 0.002

# The effective blend duration is STRUCTURAL, not latency-driven.
#
# Per CS0.3's validated seam model (cs03_seam_model.py, CS03_RESULTS.md
# section 7), the controller blends from the state it LAST COMMANDED -- the
# sample one control period BEFORE adoption -- to the incoming chunk's first
# point, which sits one sample spacing after the adoption sample. So
#
#     dt_eff = sample_dt + (t[m] - t[m-1]) = sample_dt + CONTROL_PERIOD_S
#
# This is one control period for every condition, regardless of adoption
# latency. It coincides numerically with CS0.3's 2.0 ms median latency, which
# is why CS0.3 could write "dt ~ 0.052 s" without separating the two; they are
# different quantities and CS0.4 keeps them apart. Adoption latency shifts
# WHEN the seam happens and enters dt_eff only through sample quantisation.
BLEND_DURATION_EXTRA_S = CONTROL_PERIOD_S

# Subscriber queue depth: must hold a whole run. 500 Hz over
# MOTION_T_S + RUN_TRAILING_S = 11.5 s is ~5750 samples. CS0.3 used 4000 for
# its 7.5 s runs; this scales with the longer run, not with the sweep.
QUEUE_DEPTH = 8000

# Floors on the swept values, with the reasons the contract gives (2.4).
MIN_SAMPLE_DT_S = 0.010   # 5 control cycles -- the fewest at which the blend
                          # shape is resolved by more than its endpoints
MIN_CHUNK_PERIOD_S = 0.25  # H = 2P = 0.5 s holds 10 points at dt = 0.05 s;
                           # also 125 control periods, far above the 2 ms loop
HORIZON_PERIOD_RATIO = 2.0  # H = 2*P, fixed (contract 2.3)

# The new guards CS0.3 did not need (contract 6.3, 7.1). A cubic traversing a
# position disagreement eps_p over dt peaks at 1.5*eps_p/dt. At the sweep
# extreme (B3: eps_p = 0.010 rad, dt = 0.010 s) that is 1.50 rad/s, so the
# refusal and the live abort sit at 2.0 rad/s: 64% of the pi rad/s joint limit
# and 33% above the largest value the frozen plan predicts.
BLEND_VEL_REFUSE_RAD_S = 2.0   # static, pre-publication refusal
ABORT_MEAS_VEL_RAD_S = 2.0     # live abort on measured joint velocity

# Jitter tolerance scales with the period (contract 7.2). CS0.3's flat 0.050 s
# was 5% of its 1.0 s period; at P = 0.25 s the same 0.050 s would be 20% and
# would wave through a jitter large enough to corrupt the seam grid.
JITTER_ABS_CAP_S = 0.050
JITTER_PERIOD_FRACTION = 0.10


def jitter_tolerance_s(chunk_period_s: float | None) -> float:
    """Publish-jitter tolerance for a condition.

    min(0.050, 0.10*P). Never looser than CS0.3's flat 0.050 s at any period.
    An unchunked condition has no publication grid, so its tolerance is the
    absolute cap and is never consulted.
    """
    if chunk_period_s is None:
        return JITTER_ABS_CAP_S
    return min(JITTER_ABS_CAP_S, JITTER_PERIOD_FRACTION * chunk_period_s)


# Repeatability criterion: CS0.3's criterion at CS0.3's VALUE, deliberately
# unchanged (contract 7.3). Reported, not a gate. CS0.3's A1 failed it at
# 75%; CS0.4's B6 is expected to fail it too, and reports the distribution
# over 117 seams rather than a 3-sample spread.
REPEATABILITY_SPREAD_TARGET = 0.25


# --------------------------------------------------------------------------
# Condition matrix (contract 2.4)
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Condition:
    """One frozen point in the sweep.

    chunk_period_s is None for an unchunked condition, which publishes a
    single message covering the whole motion and therefore has no seam.
    """
    name: str
    chunk_period_s: float | None
    sample_dt_s: float
    eps_pos_rad: float
    role: str

    # -- derived geometry, all from the frozen rules rather than typed in ---

    @property
    def chunked(self) -> bool:
        return self.chunk_period_s is not None

    @property
    def horizon_s(self) -> float:
        """H = 2*P for a chunked condition; the whole motion otherwise."""
        if not self.chunked:
            return MOTION_T_S
        return HORIZON_PERIOD_RATIO * self.chunk_period_s

    @property
    def n_chunks(self) -> int:
        if not self.chunked:
            return 1
        return int(math.floor(MOTION_T_S / self.chunk_period_s + 1e-9))

    @property
    def n_seams(self) -> int:
        return self.n_chunks - 1 if self.chunked else 0

    @property
    def points_per_chunk(self) -> int:
        return int(round(self.horizon_s / self.sample_dt_s))

    @property
    def blend_cycles(self) -> float:
        """How many 2 ms control cycles the blend window spans."""
        return self.sample_dt_s / CONTROL_PERIOD_S

    # -- advance predictions (contract 6.2), NOT measurements ---------------

    @property
    def predicted_dt_eff_s(self) -> float:
        """Effective blend duration: nominal spacing + one control period.

        Structural, not latency-driven -- see BLEND_DURATION_EXTRA_S.
        """
        return self.sample_dt_s + BLEND_DURATION_EXTRA_S

    @property
    def first_sample_decay_factor(self) -> float:
        """How much of a(0) survives to the first observable sample.

        The blend acceleration is linear in tau and the earliest sample inside
        it sits at tau = one control period, so a position-disagreement seam
        is already down by 2*CONTROL_PERIOD_S/dt_eff when first seen. This is
        a MEASUREMENT-CHAIN bias, not a physical effect (contract 6.4).
        """
        return 1.0 - 2.0 * CONTROL_PERIOD_S / self.predicted_dt_eff_s

    def predicted_seam_acc_at_first_sample_rad_s2(self) -> float:
        """What a first-sample measurement is predicted to actually see."""
        return (self.predicted_seam_acc_rad_s2(self.predicted_dt_eff_s)
                * self.first_sample_decay_factor)

    def predicted_seam_acc_rad_s2(self, dt_s: float | None = None) -> float:
        """6*eps_p/dt^2 -- the leading-order seam acceleration.

        Contract 6.1: at a seam the controller blends from its last commanded
        state on the unperturbed reference to the incoming chunk's first
        point, and the reference-velocity terms of
        a(0) = 6*dp/dt^2 - (4*v0 + 2*v1)/dt cancel EXACTLY at leading order,
        leaving a dependence on the disagreement and the blend duration only.
        A prediction, not a measurement.
        """
        dt = self.sample_dt_s if dt_s is None else dt_s
        return 6.0 * self.eps_pos_rad / dt ** 2

    def predicted_peak_blend_vel_rad_s(self, dt_s: float | None = None) -> float:
        """1.5*eps_p/dt -- peak velocity of a cubic traversing eps_p over dt.

        The position excursion is bounded by eps_p itself and does NOT grow as
        dt shrinks; only its rate does. This is the transient no check on the
        published points can see (see module docstring).
        """
        dt = self.sample_dt_s if dt_s is None else dt_s
        return 1.5 * abs(self.eps_pos_rad) / dt


# The frozen nine. Order is the contract's.
CONDITION_LIST: tuple[Condition, ...] = (
    Condition("B0",  None, 0.05, 0.000,
              "uninterrupted baseline; re-measures the artefact floor"),
    Condition("B0b", None, 0.01, 0.000,
              "spacing control: is the floor a property of the measurement "
              "chain rather than of dt?"),
    Condition("B1",  1.00, 0.05, 0.010,
              "spacing-sweep anchor; the CS0.3-A2 geometry at T = 10 s"),
    Condition("B2",  1.00, 0.02, 0.010, "spacing sweep"),
    Condition("B3",  1.00, 0.01, 0.010, "spacing sweep, 1/dt^2 extreme"),
    Condition("B4",  0.50, 0.05, 0.010, "period sweep, 2x seam rate"),
    Condition("B5",  0.25, 0.05, 0.010, "period sweep, 4x seam rate"),
    Condition("B6",  0.25, 0.05, 0.000,
              "consistent chunks at high seam count -- the A1 distribution"),
    Condition("B7",  1.00, 0.01, 0.002,
              "eps_p linearity at fixed dt, against B3"),
)

CONDITIONS = tuple(c.name for c in CONDITION_LIST)
BY_NAME = {c.name: c for c in CONDITION_LIST}

# The two orthogonal sweeps, named so the analysis reports each with the other
# factor held fixed (acceptance criterion 7).
SPACING_SWEEP = ("B1", "B2", "B3")   # P and eps_p held, dt varies
PERIOD_SWEEP = ("B1", "B4", "B5")    # dt and eps_p held, P varies
BASELINES = ("B0", "B0b")
EPS_PAIR = ("B3", "B7")              # dt held, eps_p varies
CONSISTENT_PAIR = ("B5", "B6")       # geometry held, eps_p removed


def condition(name: str) -> Condition:
    if name not in BY_NAME:
        raise ValueError(f"unknown CS0.4 condition {name!r}; "
                         f"expected one of {CONDITIONS}")
    return BY_NAME[name]


# --------------------------------------------------------------------------
# Reference motion (contract 2.2) -- CS0.3's shape, CS0.4's duration
# --------------------------------------------------------------------------

def reference_state(t: float, p0: list[float]) -> tuple[list[float], list[float], list[float]]:
    """Reference position, velocity and acceleration at motion time t.

    Same quintic as CS0.3 (s = 10*tau^3 - 15*tau^4 + 6*tau^5, so
    s' = s'' = 0 at both ends and the uninterrupted reference has no
    acceleration step at start or end), evaluated over MOTION_T_S = 10.0 s.
    """
    tau = t / MOTION_T_S
    s, d1, d2, _ = quintic_s(tau)
    pos = [p0[i] + DELTA[i] * s for i in range(len(p0))]
    vel = [DELTA[i] * d1 / MOTION_T_S for i in range(len(p0))]
    acc = [DELTA[i] * d2 / (MOTION_T_S ** 2) for i in range(len(p0))]
    return pos, vel, acc


def reference_peaks() -> dict:
    """Analytic peak |velocity|, |acceleration| and |jerk| of the reference.

    max|s'| = 1.875, max|s''| = 10/sqrt(3), max|s'''| = 60.
    """
    return dict(
        peak_abs_vel_rad_s=[abs(d) * 1.875 / MOTION_T_S for d in DELTA],
        peak_abs_acc_rad_s2=[abs(d) * (10.0 / math.sqrt(3.0)) / MOTION_T_S ** 2
                             for d in DELTA],
        peak_abs_jerk_rad_s3=[abs(d) * 60.0 / MOTION_T_S ** 3 for d in DELTA],
    )


# --------------------------------------------------------------------------
# Chunk construction (contract 2.5)
# --------------------------------------------------------------------------

# CS0.3's dataclasses are reused directly: the wire format and the publisher
# are the same, only the geometry differs.
ChunkPoint = C3.ChunkPoint
Chunk = C3.Chunk


def _perturbation(cond: Condition, k: int) -> tuple[list[float], list[float]]:
    """Position and velocity offsets for chunk k of `cond`.

    Odd chunks carry the offset, even chunks do not, so the commanded path
    alternates about the reference: every seam carries a disagreement of
    exactly eps_p and the motion does not drift away from the reference.
    Chunk 0 is always unperturbed, so every condition starts identically.

    The velocity offset is ZERO in every CS0.4 condition (contract section 0):
    seam-only velocity isolation is CS0.3's deferred follow-up, and mixing it
    in here would reintroduce the seam-vs-intra-chunk confound CS0.3 flagged.
    """
    zero = [0.0] * N
    if not cond.chunked or cond.eps_pos_rad == 0.0 or k % 2 == 0:
        return list(zero), list(zero)
    return [cond.eps_pos_rad] * N, list(zero)


def build_chunk(cond: Condition, k: int, p0: list[float]) -> Chunk:
    """Build chunk k of `cond`.

    Chunk k is the reference sampled at cond.sample_dt_s spacing over motion
    time (t_k + dt) .. (t_k + H), expressed as time_from_start relative to the
    chunk's own arrival, where t_k = k * P.

    The first point sits one dt ahead of arrival, so the controller has a dt
    window in which to blend from its last commanded state to the chunk's
    first point. THAT WINDOW IS THE SEAM UNDER TEST, and its duration is what
    CS0.4 sweeps.

    An unchunked condition is the degenerate case: one chunk, horizon = the
    whole motion, no seam.
    """
    dt = cond.sample_dt_s
    t_k = 0.0 if not cond.chunked else k * cond.chunk_period_s
    pos_off, vel_off = _perturbation(cond, k)

    points: list[ChunkPoint] = []
    for j in range(1, cond.points_per_chunk + 1):
        tfs = j * dt
        pos, vel, _ = reference_state(t_k + tfs, p0)
        points.append(ChunkPoint(
            time_from_start_s=tfs,
            positions=[pos[i] + pos_off[i] for i in range(N)],
            velocities=[vel[i] + vel_off[i] for i in range(N)],
        ))

    # Mandatory zero-velocity stop tail -- see module docstring. Only the LAST
    # point's velocity is replaced; its position is untouched, so the commanded
    # geometric path is unchanged. Zeroed AFTER perturbation, so the tail is
    # never perturbed.
    points[-1].velocities = [0.0] * N
    return Chunk(index=k, condition=cond.name, nominal_offset_s=t_k,
                 points=points, pos_offset_applied=pos_off,
                 vel_offset_applied=vel_off)


def build_plan(cond: Condition, p0: list[float]) -> list[Chunk]:
    return [build_chunk(cond, k, p0) for k in range(cond.n_chunks)]


def home_chunk(p0: list[float], start: list[float]) -> Chunk:
    """Single-message quintic move from `start` to p0, zero velocity at both
    ends. Identical to CS0.3's, reused so starting conditions are the same."""
    return C3.home_chunk(p0, start)


# --------------------------------------------------------------------------
# Guards (contract 6.3, 7.1)
# --------------------------------------------------------------------------

def envelope_bounds(p0: list[float]) -> list[tuple[float, float]]:
    """Per-joint [min, max] commanded position the frozen plan may ever ask
    for, including the largest perturbation in the whole condition matrix.

    CS0.4's largest eps_p is 0.010 rad, the same as CS0.3's, so this envelope
    is identical to CS0.3's and its measured clearance evidence is directly
    comparable. Preflight still re-measures the clearance (contract 1).
    """
    eps_max = max(c.eps_pos_rad for c in CONDITION_LIST)
    bounds = []
    for i, d in enumerate(DELTA):
        lo = min(p0[i], p0[i] + d) - eps_max - ENVELOPE_MARGIN_RAD
        hi = max(p0[i], p0[i] + d) + eps_max + ENVELOPE_MARGIN_RAD
        bounds.append((lo, hi))
    return bounds


def assert_plan_within_envelope(plan: list[Chunk], p0: list[float]) -> dict:
    """Refuse to publish a plan that leaves the frozen envelope or the robot's
    own joint limits. Checks commanded POINT values only -- see
    assert_predicted_blend_safe for the transient this cannot see."""
    bounds = envelope_bounds(p0)
    obs_lo = [math.inf] * N
    obs_hi = [-math.inf] * N
    obs_vel = [0.0] * N
    for chunk in plan:
        for pt in chunk.points:
            for i in range(N):
                obs_lo[i] = min(obs_lo[i], pt.positions[i])
                obs_hi[i] = max(obs_hi[i], pt.positions[i])
                obs_vel[i] = max(obs_vel[i], abs(pt.velocities[i]))
    violations = []
    for i in range(N):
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
        raise RuntimeError("ENVELOPE VIOLATION, nothing published:\n  "
                           + "\n  ".join(violations))
    return dict(frozen_bounds=bounds, commanded_min=obs_lo, commanded_max=obs_hi,
                commanded_abs_vel_max=obs_vel)


def cubic_initial_acceleration(p0: float, v0: float, p1: float, v1: float,
                               dt: float) -> float:
    """a(0) of the cubic Hermite through (p0,v0) at t=0 and (p1,v1) at t=dt.

    Same expression as cs03_seam_model.cubic_initial_acceleration, restated
    here rather than imported so that this module's guard does not depend on
    an analysis module. The duplication is deliberate and the self-test
    asserts the two agree.
    """
    return 6.0 * (p1 - p0) / dt ** 2 - (4.0 * v0 + 2.0 * v1) / dt


def cubic_acceleration_at(p0: float, v0: float, p1: float, v1: float,
                          dt: float, tau: float) -> float:
    """Acceleration of that cubic at offset `tau` into a blend of duration dt.

    WHY THIS EXISTS, AND WHY a(0) IS NOT ENOUGH.
    The cubic's acceleration is LINEAR in tau, running from a(0) to
    a(dt) = -a(0) + (small reference terms). The controller publishes
    controller_state once per control period, so the EARLIEST sample that can
    fall inside a blend sits at tau = one control period -- never at tau = 0.
    By then a position-disagreement seam has already decayed by
    2*CONTROL_PERIOD_S/dt:

        dt = 0.052 s  ->  -7.7 %
        dt = 0.022 s  -> -18.2 %
        dt = 0.012 s  -> -33.3 %

    Comparing that sample against a(0) therefore understates the seam, and
    understates it MORE at small dt -- which drags a naive 1/dt^2 fit from
    -2.00 to about -1.78 and would look like a falsification of the law. The
    analysis compares like with like by predicting a(tau) at each seam's own
    measured sample offset. See contract section 6.4.
    """
    s = tau / dt
    return (((12.0 * s - 6.0) * p0 + (6.0 * s - 4.0) * dt * v0
             + (-12.0 * s + 6.0) * p1 + (6.0 * s - 2.0) * dt * v1) / dt ** 2)


def cubic_peak_abs_velocity(p0: float, v0: float, p1: float, v1: float,
                            dt: float) -> float:
    """Peak |velocity| of that cubic over [0, dt].

    The Hermite velocity is a quadratic in s = t/dt:
        v(s) = (dp*(6s - 6s^2) + dt*(v0*(3s^2 - 4s + 1) + v1*(3s^2 - 2s)))/dt
    so the extremum is at the single stationary point of that quadratic when
    it lies inside [0, 1]; the endpoints are checked regardless. For
    v0 = v1 = 0 this reduces to 1.5*|dp|/dt.
    """
    if dt <= 0.0:
        return float("inf")
    dp = p1 - p0
    # v(s)*dt = a2*s^2 + a1*s + a0
    a2 = -6.0 * dp + 3.0 * dt * (v0 + v1)
    a1 = 6.0 * dp - 4.0 * dt * v0 - 2.0 * dt * v1
    a0 = dt * v0
    cands = [0.0, 1.0]
    if abs(a2) > 1e-18:
        s_star = -a1 / (2.0 * a2)
        if 0.0 < s_star < 1.0:
            cands.append(s_star)
    return max(abs(a2 * s * s + a1 * s + a0) / dt for s in cands)


def predicted_blend_extremes(plan: list[Chunk], cond: Condition,
                             p0: list[float]) -> dict:
    """Reconstruct every seam's blend from the frozen plan and predict its
    peak velocity and initial acceleration, per joint.

    The "before" state is the OUTGOING chunk k-1's own commanded state at the
    moment of replacement: the reference at motion time t_k PLUS chunk k-1's
    position offset. That offset matters. Under odd-chunk alternation an
    odd-indexed incoming chunk replaces an unperturbed one (dp = +eps_p) while
    an even-indexed one replaces a perturbed one (dp = -eps_p), so the two
    seam parities have opposite sign and equal magnitude. Treating the
    outgoing state as always unperturbed would double dp on every even seam
    and silently overstate half the predictions.

    The "after" state is the incoming chunk's first point. The blend duration
    is the nominal sample spacing; the real one also carries adoption latency,
    which makes the true acceleration SMALLER, so the nominal spacing is the
    conservative choice for a guard.

    This is a PREDICTION from the contract's model, used to refuse a plan
    before anything is published. It is not a measurement and the analysis
    does not use it.
    """
    seams = []
    for chunk in plan:
        if chunk.index < 1:
            continue
        t_k = chunk.nominal_offset_s
        p_ref, v_b, _ = reference_state(t_k, p0)
        # The outgoing chunk is k-1, and it carries its OWN offset.
        out_off, _ = _perturbation(cond, chunk.index - 1)
        p_b = [p_ref[i] + out_off[i] for i in range(N)]
        dt = cond.sample_dt_s
        per_joint = []
        for i in range(N):
            p_1 = chunk.points[0].positions[i]
            v_1 = chunk.points[0].velocities[i]
            per_joint.append(dict(
                joint=ARM_JOINTS[i],
                a_entry_rad_s2=cubic_initial_acceleration(p_b[i], v_b[i],
                                                          p_1, v_1, dt),
                peak_abs_vel_rad_s=cubic_peak_abs_velocity(p_b[i], v_b[i],
                                                           p_1, v_1, dt),
            ))
        seams.append(dict(chunk_index=chunk.index, seam_motion_time_s=t_k,
                          blend_duration_s=dt, per_joint=per_joint))
    flat_v = [j["peak_abs_vel_rad_s"] for s in seams for j in s["per_joint"]]
    flat_a = [abs(j["a_entry_rad_s2"]) for s in seams for j in s["per_joint"]]
    return dict(
        condition=cond.name, seams=len(seams), per_seam=seams,
        predicted_peak_blend_vel_rad_s=max(flat_v, default=0.0),
        predicted_peak_seam_acc_rad_s2=max(flat_a, default=0.0),
        closed_form_peak_blend_vel_rad_s=cond.predicted_peak_blend_vel_rad_s(),
        closed_form_seam_acc_rad_s2=cond.predicted_seam_acc_rad_s2(),
        refuse_threshold_rad_s=BLEND_VEL_REFUSE_RAD_S,
    )


def assert_predicted_blend_safe(plan: list[Chunk], cond: Condition,
                                p0: list[float]) -> dict:
    """Refuse a plan whose predicted peak blend velocity exceeds
    BLEND_VEL_REFUSE_RAD_S, before a single message is published.

    This guard exists because the envelope guard cannot see it: every CS0.4
    commanded POINT carries a reference velocity below 0.066 rad/s, while the
    controller internally commands up to ~1.5 rad/s for 10 ms at condition B3.
    """
    pred = predicted_blend_extremes(plan, cond, p0)
    v = pred["predicted_peak_blend_vel_rad_s"]
    if v > BLEND_VEL_REFUSE_RAD_S:
        raise RuntimeError(
            f"PREDICTED BLEND VELOCITY VIOLATION, nothing published: "
            f"{cond.name} predicts a peak blend velocity of {v:.4f} rad/s, "
            f"above the {BLEND_VEL_REFUSE_RAD_S} rad/s refusal threshold "
            f"(eps_p={cond.eps_pos_rad} rad, dt={cond.sample_dt_s} s)")
    if v > LIMIT_VEL_RAD_S:                                   # pragma: no cover
        raise RuntimeError(f"{cond.name} predicts a blend velocity beyond the "
                           f"pi rad/s joint limit")
    return pred


# --------------------------------------------------------------------------
# Evidence helpers
# --------------------------------------------------------------------------

def evidence_root(tag: str) -> Path:
    return REPO / "evidence" / f"cs04_{tag}_{time.strftime('%Y%m%d_%H%M%S')}"


def contract_snapshot(cond: Condition) -> dict:
    """Everything about a condition that the contract froze, recorded into
    every run's evidence so a run can be audited against the contract without
    re-reading this module."""
    return dict(
        milestone="CS0.4",
        contract="docs/chunk_safety/CS04_EXPERIMENT_CONTRACT.md",
        condition=cond.name, role=cond.role,
        chunk_period_s=cond.chunk_period_s, horizon_s=cond.horizon_s,
        sample_dt_s=cond.sample_dt_s, blend_window_control_cycles=cond.blend_cycles,
        eps_pos_rad=cond.eps_pos_rad, eps_vel_rad_s=0.0,
        n_chunks=cond.n_chunks, n_seams=cond.n_seams,
        points_per_chunk=cond.points_per_chunk,
        motion_T_s=MOTION_T_S, delta=DELTA,
        abort_tracking_err_rad=ABORT_TRACKING_ERR_RAD,
        abort_meas_vel_rad_s=ABORT_MEAS_VEL_RAD_S,
        jitter_tolerance_s=jitter_tolerance_s(cond.chunk_period_s),
        predicted_seam_acc_at_nominal_dt_rad_s2=cond.predicted_seam_acc_rad_s2(),
        predicted_seam_acc_at_dt_eff_rad_s2=cond.predicted_seam_acc_rad_s2(
            cond.predicted_dt_eff_s),
        predicted_seam_acc_at_first_sample_rad_s2=(
            cond.predicted_seam_acc_at_first_sample_rad_s2()),
        first_sample_decay_factor=cond.first_sample_decay_factor,
        predicted_dt_eff_s=cond.predicted_dt_eff_s,
        predicted_peak_blend_vel_rad_s=cond.predicted_peak_blend_vel_rad_s(),
        header_stamp="zero (controller start-now mode)",
        note="predicted_* are ADVANCE PREDICTIONS from contract section 6, "
             "not measurements",
    )


# --------------------------------------------------------------------------
# Raw-evidence CSV schema (contract 3)
#
# Identical to CS0.3's schema, so cs03_analyze's reviewed loaders read CS0.4
# evidence unchanged and the two milestones' raw data are interchangeable.
#
# It lives in this ROS-free module, not in the runner, for two reasons: the
# schema is a data-format concern rather than a ROS one, and keeping it here
# means the "an empty array is written as empty cells, never as zeros" rule
# is testable offline, with no ROS runtime present.
# --------------------------------------------------------------------------

CS_HEADER = (["sim_time_s", "wall_monotonic_s",
              "ref_time_from_start_s", "fb_time_from_start_s"]
             + [f"ref_pos_{j}" for j in ARM_JOINTS]
             + [f"ref_vel_{j}" for j in ARM_JOINTS]
             + [f"ref_acc_{j}" for j in ARM_JOINTS]
             + [f"fb_pos_{j}" for j in ARM_JOINTS]
             + [f"fb_vel_{j}" for j in ARM_JOINTS]
             + [f"err_pos_{j}" for j in ARM_JOINTS]
             + [f"err_vel_{j}" for j in ARM_JOINTS]
             + [f"out_pos_{j}" for j in ARM_JOINTS]
             + ["len_ref_pos", "len_ref_vel", "len_ref_acc", "len_ref_eff",
                "len_fb_pos", "len_fb_vel", "len_fb_acc",
                "len_err_pos", "len_err_vel", "len_err_acc",
                "len_out_pos", "len_out_vel", "len_out_acc"])

JS_HEADER = (["sim_time_s", "wall_monotonic_s"]
             + [f"meas_pos_{j}" for j in ARM_JOINTS]
             + [f"meas_vel_{j}" for j in ARM_JOINTS]
             + ["len_velocity", "len_effort"])


def _blank(k: int) -> list[str]:
    return [""] * k


def write_cs_csv(path: Path, rows: list[tuple]) -> None:
    """Write controller_state rows.

    An EMPTY array is written as empty CSV cells, NEVER as 0.0. The
    per-sample array lengths are written alongside the values, so the audit
    of which fields this controller actually populates lives in the evidence
    rather than only in a sentence in the report.
    """
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(CS_HEADER)
        for r in rows:
            (sim, wall, rtfs, ftfs, rp, rv, ra, fp, fv, ep, ev, op,
             lrp, lrv, lra, lre, lfp, lfv, lfa, lep, lev, lea,
             lop, lov, loa) = r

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
