#!/usr/bin/env python3
"""CS0.4 PRIMARY -- reusable rolling trajectory streaming adapter + watchdog.

SCOPE
    This module is the streaming EXECUTION ARCHITECTURE that CS0.4's primary
    matrix (S0-S3, docs/chunk_safety/CS04_STREAMING_CONTRACT.md) qualifies.
    It is deliberately separate from cs04_common.py / cs04_run_condition.py,
    which implement the SUPPLEMENTARY nine-condition seam-response
    characterisation campaign (B0-B7). Those two things answer different
    questions and must not be conflated:

      * B0-B7  characterise the CONTROLLER's blend response to a commanded
               disagreement, by sweeping the blend window and the seam rate.
               Classification: measurement of controller physics.
      * S0-S3  qualify an ADAPTER that converts a policy's action chunks into
               a continuously republished JointTrajectory stream, and the
               watchdog that stops the robot when the policy stops talking.
               Classification: qualification of an execution architecture.

    Nothing here edits production code, production config, a validated
    constant, or any CS0.3/CS0.4 existing file. It IMPORTS cs04_common (and
    through it cs03_common) read-only and reuses their reviewed primitives.

NO ROS IN THIS MODULE
    Everything below is pure Python with an injected clock and an injected
    publish sink. That is not a stylistic choice: it is what makes the
    safety-critical logic -- the watchdog trip condition, the bounded stop,
    and the pre-publication guards -- testable with no simulator and no ROS
    runtime (cs04_stream_selftest.py). The ROS node is a thin wrapper that
    supplies a clock, a `reference` state reader, and a publisher.

THE FIVE INTERVALS, KEPT APART ON PURPOSE (contract section 1)
    Conflating any two of these is the single easiest way to get a streaming
    qualification wrong, so each has its own name here and nowhere does one
    stand in for another:

      t_ctrl          controller update interval          0.002 s  (500 Hz)
      t_policy_sample policy sampling interval            0.010 s  (100 Hz)
                      == WAYPOINT SPACING inside a message
      t_chunk         policy chunk GENERATION interval    0.250 s  (4 Hz)
      t_pub           trajectory message PUBLICATION
                      interval                            0.020 s  (50 Hz)
                                                       or 0.010 s (100 Hz)
      lookahead       offset from "now" to the FIRST
                      point of a published message        0.100 s

    THE BLEND WINDOW IS THE LOOKAHEAD, NOT THE WAYPOINT SPACING.
    CS0.3 and the supplementary B0-B7 campaign have lookahead == waypoint
    spacing by construction (each chunk's first point sits one sample spacing
    ahead), so in those experiments the two are numerically identical and the
    distinction never had to be drawn. In a real rolling adapter they are
    independent, and it is the lookahead that sets the duration the controller
    interpolates across. Carrying CS0.3's "blend window = sample spacing"
    sentence into a streaming design would predict a 10 ms blend where the
    architecture actually produces a 100 ms one -- a 100x error in predicted
    seam acceleration, since it scales as 1/window^2.

HOW A MESSAGE IS SHAPED
    Every published TRACK message is, in order:

      1. nothing at all for `lookahead` seconds -- the controller is left to
         blend from its own last commanded state to point 1;
      2. policy waypoints resampled at `t_policy_sample` spacing, covering
         [lookahead, lookahead + track_horizon];
      3. a PASSIVE STOP TAIL: a bounded brake ramp to exactly zero velocity
         over `stop_ramp_s`.

    The tail is not decoration. JointTrajectoryController 4.40.1 runs with
    allow_nonzero_velocity_at_trajectory_end = false (MEASURED, CS0.3 live
    preflight: docs/chunk_safety/results/cs03_preflight_report.json,
    effective_params.effective), so it REJECTS any trajectory whose final
    point carries velocity. A terminal zero is therefore mandatory, not
    optional -- and since one has to exist anyway, it is shaped as a proper
    acceleration-bounded brake rather than as a single zeroed point.

    The consequence is the architecture's most important safety property:
    IF PUBLICATION STOPS FOR ANY REASON, THE ROBOT PERFORMS A BOUNDED BRAKE
    TO REST ON ITS OWN, with no watchdog involvement and no further messages.
    A single zeroed last point would instead ask the controller to go from
    the policy velocity to zero across one waypoint spacing -- at 0.0656 rad/s
    over 0.010 s that is ~6.6 rad/s^2, above the only acceleration figure this
    repository carries (pi rad/s^2, and that one is a stated convention rather
    than a measured UR5e spec: see ur5e_robotiq_moveit_config/config/
    joint_limits.yaml's own header). The brake tail replaces that with a
    profile whose peak is computed and refused against a budget.

    The watchdog's ACTIVE stop then exists to pre-empt the passive one, so
    that a stall is detected and reported rather than merely survived, and so
    the stop begins from a known trip time instead of whenever the last
    message happened to run out.

WHAT THE WATCHDOG DOES AND DOES NOT KEY ON
    The trip condition is a function of (now, upstream buffer state) ONLY. It
    never consults the publication counter, the publication interval, or how
    many messages have been sent. That independence is the point: an adapter
    that republishes happily at 100 Hz off a policy that died 2 s ago must
    trip at exactly the same instant as one republishing at 50 Hz.
    cs04_stream_selftest.py asserts that equality directly.

    Stale commands are NOT republished indefinitely. On trip the adapter
    publishes exactly ONE stop message and then publishes nothing further,
    ever, until an explicit rearm() with fresh upstream data. There is no
    auto-rearm and no retry: this repository's rule is to record a stall and
    let the caller decide (gripper_close_and_hold, scripts/lib/gz_settle.sh).
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs04_common as C

# --------------------------------------------------------------------------
# Inherited read-only from CS0.4/CS0.3. Named here so a reader can see what
# this module did NOT redefine.
# --------------------------------------------------------------------------

ARM_JOINTS = C.ARM_JOINTS
N = C.N
CONTROL_PERIOD_S = C.CONTROL_PERIOD_S           # 0.002 s, MEASURED (CS0.3)
CONTROLLER_UPDATE_RATE_HZ = C.CONTROLLER_UPDATE_RATE_HZ
LIMIT_POS_RAD = C.LIMIT_POS_RAD                 # 2*pi
LIMIT_VEL_RAD_S = C.LIMIT_VEL_RAD_S             # pi
ABORT_TRACKING_ERR_RAD = C.ABORT_TRACKING_ERR_RAD
MOTION_T_S = C.MOTION_T_S                       # 10.0 s
ChunkPoint = C.ChunkPoint
reference_state = C.reference_state
envelope_bounds = C.envelope_bounds
load_p0 = C.load_p0

# --------------------------------------------------------------------------
# Verified joint limits (contract section 5.1, audit item 6).
#
# All six arm joints: max_velocity = pi rad/s. Cross-checked against BOTH
#   ur5e_robotiq_moveit_config/config/joint_limits.yaml   (this repo)
#   /opt/ros/jazzy/share/ur_description/config/ur5e/joint_limits.yaml (vendor,
#       180 deg/s, sourced to the UR5e user manual v5.8)
# so LIMIT_VEL_RAD_S = pi is the APPLICABLE limit, not an assumption.
#
# Acceleration: the vendor file states has_acceleration_limits: false and
# "acceleration limits are not publicly available". The repo's MoveIt file
# supplies pi rad/s^2 per joint and its own header says that figure is "a
# common convention when the real per-joint acceleration spec isn't available
# from the vendor description, not a measured UR5e figure". This module
# therefore does NOT treat pi rad/s^2 as a limit. It budgets the brake
# against A_STOP_BUDGET_RAD_S2 below, which is a deliberately smaller,
# self-imposed figure, and reports the ratio to the convention.
# --------------------------------------------------------------------------

JOINT_VEL_LIMIT_RAD_S = math.pi
JOINT_ACC_CONVENTION_RAD_S2 = math.pi    # convention, NOT a measured limit
A_STOP_BUDGET_RAD_S2 = 1.0               # self-imposed brake budget, 32% of
                                         # the convention above

# Live abort on measured joint velocity, PRIMARY matrix (contract 5.2).
#
# The supplementary B0-B7 campaign uses 2.0 rad/s because its own frozen plan
# predicts a 1.566 rad/s blend transient at condition B3. The primary matrix
# injects NO disagreement, so nothing in it predicts a transient anywhere near
# that: the policy reference peaks at 0.0656 rad/s and the brake never exceeds
# it. A 2.0 rad/s abort would therefore sit ~30x above anything the experiment
# expects and could not tripwire a real fault. The primary matrix uses a
# tighter abort and keeps 2.0 rad/s as an unchanged hard backstop.
ABORT_MEAS_VEL_PRIMARY_RAD_S = 0.5       # 7.6x peak reference, 16% of pi
ABORT_MEAS_VEL_BACKSTOP_RAD_S = C.ABORT_MEAS_VEL_RAD_S   # 2.0, inherited

# The SAME 0.5 rad/s primary threshold, applied to the controller's own
# `reference.velocities` -- the COMMANDED velocity after the controller's
# spline interpolation -- and not only to the measured joint velocity.
#
# One threshold, two independent readings. They are deliberately equal: the
# quantity being bounded is joint velocity, and there is no engineering reason
# for the commanded bound to differ from the measured one. Keeping them as
# separate named constants is what lets a future revision move one without
# silently moving the other.
#
# Why the reference arm is not redundant with the measured arm:
#   - Every pre-publication guard sees only the message's own waypoints. The
#     controller resamples BETWEEN them, so a commanded excursion that exists
#     only at an interpolated instant is invisible to the guards.
#   - open_loop_control = true is MEASURED on this controller (CS0.3 live
#     preflight), so its reference advances from what it last commanded, not
#     from feedback. The reference can therefore run away while the measured
#     joint is still lagging behind it.
#   - On a compliant or saturated joint the measured velocity can stay below
#     0.5 rad/s while the commanded velocity does not. That is exactly the
#     fault the primary abort exists to catch, and the measured arm alone
#     cannot see it.
ABORT_REF_VEL_PRIMARY_RAD_S = ABORT_MEAS_VEL_PRIMARY_RAD_S   # 0.5, same bound

# Pre-publication refusal on the predicted blend transient. Reuses CS0.4's
# existing constant unchanged -- the guard is the same guard, applied to a
# message built by a different producer.
BLEND_VEL_REFUSE_RAD_S = C.BLEND_VEL_REFUSE_RAD_S        # 2.0


# --------------------------------------------------------------------------
# The bounded brake profile.
# --------------------------------------------------------------------------
#
# g(tau) = tau - tau^3 + 0.5*tau^4,  tau = t/T, chosen by its boundary
# conditions rather than picked for looks:
#
#   g(0)   = 0     starts where the robot is
#   g'(0)  = 1     starts at the CURRENT velocity -> no velocity step at the
#                  seam where the brake is adopted
#   g''(0) = 0     starts at zero acceleration -> no acceleration step either
#   g'(1)  = 0     ends at rest, which the controller requires
#   g''(1) = 0     ends at zero acceleration -> no jerk kick at touchdown
#
# Consequences used as guarantees elsewhere in this module:
#
#   g(1) = 0.5                 stop distance is exactly 0.5*v0*T
#   min g''  = -1.5 at tau=0.5 peak |decel| is exactly 1.5*|v0|/T
#   g' >= 0 on [0, 1]          the brake NEVER reverses direction, so it
#                              cannot overshoot and come back
#
# All four are asserted numerically in cs04_stream_selftest.py rather than
# trusted from this comment.

BRAKE_G1 = 0.5                  # g(1)
BRAKE_PEAK_G2 = 1.5             # max |g''|


def brake_g(tau: float) -> tuple[float, float, float]:
    """(g, g', g'') of the brake shape function at tau in [0, 1]."""
    if tau <= 0.0:
        return 0.0, 1.0, 0.0
    if tau >= 1.0:
        return BRAKE_G1, 0.0, 0.0
    g = tau - tau ** 3 + 0.5 * tau ** 4
    d1 = 1.0 - 3.0 * tau ** 2 + 2.0 * tau ** 3
    d2 = -6.0 * tau + 6.0 * tau ** 2
    return g, d1, d2


def brake_peak_accel_rad_s2(v0_max_abs: float, ramp_s: float) -> float:
    """Peak |acceleration| of the brake. Exactly 1.5*|v0|/T."""
    if ramp_s <= 0.0:
        return float("inf")
    return BRAKE_PEAK_G2 * abs(v0_max_abs) / ramp_s


def brake_distance_rad(v0: float, ramp_s: float) -> float:
    """Signed distance the brake travels. Exactly 0.5*v0*T."""
    return BRAKE_G1 * v0 * ramp_s


def required_brake_ramp_s(v0_max_abs: float,
                          a_budget: float = A_STOP_BUDGET_RAD_S2) -> float:
    """Shortest ramp whose peak |decel| stays inside the budget."""
    if a_budget <= 0.0:
        return float("inf")
    return BRAKE_PEAK_G2 * abs(v0_max_abs) / a_budget


def brake_points(p_start: list[float], v_start: list[float], t_start_s: float,
                 ramp_s: float, dt_s: float) -> list[ChunkPoint]:
    """Brake waypoints, ending at EXACTLY zero velocity.

    One common ramp duration for every joint, so the joints stay synchronised
    and the braking path does not deviate from the direction of travel. The
    final point's velocities are set to literal 0.0 -- not "small" -- because
    validate_trajectory_msg() rejects |v| > float epsilon at the end.
    """
    n = max(1, int(round(ramp_s / dt_s)))
    pts: list[ChunkPoint] = []
    for i in range(1, n + 1):
        tau = min(1.0, (i * dt_s) / ramp_s)
        g, d1, _ = brake_g(tau)
        pos = [p_start[j] + v_start[j] * ramp_s * g for j in range(len(p_start))]
        vel = [v_start[j] * d1 for j in range(len(v_start))]
        if i == n:
            vel = [0.0] * len(v_start)
        pts.append(ChunkPoint(time_from_start_s=t_start_s + i * dt_s,
                              positions=pos, velocities=vel))
    return pts


# --------------------------------------------------------------------------
# Configuration -- and the inequalities that make a configuration legal.
# --------------------------------------------------------------------------

class ConfigRefused(ValueError):
    """A streaming configuration that violates a contract inequality."""


class MessageRefused(RuntimeError):
    """A message that failed a pre-publication guard. Never published."""


@dataclass(frozen=True)
class StreamConfig:
    """One frozen streaming configuration.

    Every field is one of the five intervals (or a derived horizon), and the
    relations between them are CHECKED, not documented and hoped for. An
    illegal combination cannot be instantiated: __post_init__ refuses it.
    """

    name: str

    # -- the five intervals -------------------------------------------------
    t_pub_s: float | None            # publication interval; None = one message
    lookahead_s: float               # now -> first point. THE BLEND WINDOW.
    t_policy_sample_s: float         # waypoint spacing inside a message
    t_chunk_s: float                 # policy chunk generation interval
    t_ctrl_s: float = CONTROL_PERIOD_S

    # -- derived horizons ---------------------------------------------------
    track_horizon_s: float = 0.400   # policy span after the lookahead
    stop_ramp_s: float = 0.200       # brake duration, passive tail AND active
    stop_lookahead_s: float = 0.020  # now -> first point of a STOP message
    policy_chunk_horizon_s: float = 1.000   # how far ahead a chunk reaches;
                                     # NOT a free choice -- see I13

    # -- watchdog -----------------------------------------------------------
    watchdog_tick_s: float = 0.010   # FIXED, independent of t_pub_s
    stale_timeout_s: float = 0.375   # upstream staleness trip

    # -- guards -------------------------------------------------------------
    a_stop_budget_rad_s2: float = A_STOP_BUDGET_RAD_S2
    abort_meas_vel_rad_s: float = ABORT_MEAS_VEL_PRIMARY_RAD_S
    abort_ref_vel_rad_s: float = ABORT_REF_VEL_PRIMARY_RAD_S

    role: str = ""

    # ---------------------------------------------------------------- derived
    @property
    def streamed(self) -> bool:
        return self.t_pub_s is not None

    @property
    def pub_rate_hz(self) -> float | None:
        return None if self.t_pub_s is None else 1.0 / self.t_pub_s

    @property
    def message_duration_s(self) -> float:
        """Total span of a TRACK message, including its brake tail."""
        return self.lookahead_s + self.track_horizon_s + self.stop_ramp_s

    @property
    def active_stop_complete_s(self) -> float:
        """Time from the last upstream ingest to the active stop reaching rest."""
        return self.stale_timeout_s + self.stop_lookahead_s + self.stop_ramp_s

    @property
    def passive_stop_begins_s(self) -> float:
        """Time from the last PUBLICATION at which the brake tail starts."""
        return self.lookahead_s + self.track_horizon_s

    @property
    def lookahead_in_pub_intervals(self) -> float | None:
        if self.t_pub_s is None:
            return None
        return self.lookahead_s / self.t_pub_s

    @property
    def blend_window_s(self) -> float:
        """Explicitly named so no caller has to guess. It is the lookahead."""
        return self.lookahead_s

    def jitter_tolerance_s(self) -> float:
        """Publish-jitter gate. Half a publication interval.

        Jitter is a timing-FIDELITY gate here, not a safety one: the lookahead
        absorbs late publication up to its own length, which is 5-10 pub
        intervals (inequality I1). At t_pub = 0.010 s this gate is 0.005 s,
        which is only 2.5 control periods and 5 /clock quanta -- demanding for
        a Python publisher, and declared in the contract as the primary risk
        to condition S2 rather than discovered during the run.
        """
        if self.t_pub_s is None:
            return 0.050
        return 0.5 * self.t_pub_s

    # ------------------------------------------------- the legality checks
    def inequalities(self) -> list[dict]:
        """Every contract inequality, with its measured slack.

        Returned rather than merely asserted so the campaign can RECORD the
        realised slack for each condition instead of recording a boolean.
        """
        out: list[dict] = []

        def ineq(tag, lhs_name, lhs, rel, rhs_name, rhs, why):
            ok = (lhs <= rhs) if rel == "<=" else (lhs < rhs)
            out.append(dict(tag=tag, statement=f"{lhs_name} {rel} {rhs_name}",
                            lhs=lhs, rhs=rhs, slack=rhs - lhs, ok=ok, why=why))

        if self.t_pub_s is not None:
            ineq("I1", "4*t_pub", 4.0 * self.t_pub_s, "<=",
                 "lookahead", self.lookahead_s,
                 "one late publication cannot leave the controller without "
                 "future points; the lookahead must be several publication "
                 "intervals deep")
            ineq("I9", "watchdog_tick", self.watchdog_tick_s, "<=",
                 "t_pub", self.t_pub_s,
                 "the watchdog must be able to trip between publications, "
                 "so its own cadence is at least as fine")
            ineq("I3", "t_chunk", self.t_chunk_s, "<",
                 "stale_timeout", self.stale_timeout_s,
                 "the nominal policy cadence must not itself look stale")
            ineq("I4", "stale_timeout + stop_lookahead + stop_ramp",
                 self.active_stop_complete_s, "<=",
                 "policy_chunk_horizon", self.policy_chunk_horizon_s,
                 "the active stop must complete inside the future the policy "
                 "has already delivered, so the robot never runs past its data")
            ineq("I5", "stale_timeout + stop_lookahead",
                 self.stale_timeout_s + self.stop_lookahead_s, "<",
                 "lookahead + track_horizon", self.passive_stop_begins_s,
                 "the active stop must pre-empt the passive brake tail, so a "
                 "stall is detected and reported rather than merely survived")
            ineq("I13", "stale_timeout + lookahead + track_horizon",
                 self.stale_timeout_s + self.passive_stop_begins_s, "<",
                 "policy_chunk_horizon", self.policy_chunk_horizon_s,
                 "upstream staleness must become detectable BEFORE the "
                 "delivered horizon runs out. Otherwise every stall is "
                 "reported as horizon exhaustion, the staleness detector is "
                 "never exercised, and the adapter spends the difference "
                 "publishing nothing at all. This inequality is why the "
                 "policy chunk horizon is a DERIVED REQUIREMENT ON THE "
                 "UPSTREAM POLICY and not a free parameter: a policy that "
                 "emits every 0.250 s must deliver at least "
                 "stale_timeout + lookahead + track_horizon of future.")
            ineq("I6", "lookahead + track_horizon", self.passive_stop_begins_s,
                 "<=", "policy_chunk_horizon", self.policy_chunk_horizon_s,
                 "a message's policy span must be covered by delivered data; "
                 "the adapter never extrapolates past what it was given")
            ineq("I7", "t_pub + jitter_tolerance",
                 self.t_pub_s + self.jitter_tolerance_s(), "<=",
                 "track_horizon", self.track_horizon_s,
                 "consecutive messages must overlap even when one is late")

        ineq("I10", "5*t_ctrl", 5.0 * self.t_ctrl_s, "<=",
             "t_policy_sample", self.t_policy_sample_s,
             "a waypoint spacing below five control cycles is not resolved by "
             "more than its endpoints (cs04_common.MIN_SAMPLE_DT_S)")
        ineq("I11", "t_ctrl", self.t_ctrl_s, "<", "lookahead", self.lookahead_s,
             "the blend must span more than a single control cycle")
        ineq("I12", "stop_lookahead", self.stop_lookahead_s, "<=",
             "lookahead", self.lookahead_s,
             "the stop must be adopted at least as promptly as a track message")
        return out

    def brake_budget(self, v0_max_abs: float) -> dict:
        """Brake arithmetic at a given entry speed, with its slack."""
        peak = brake_peak_accel_rad_s2(v0_max_abs, self.stop_ramp_s)
        need = required_brake_ramp_s(v0_max_abs, self.a_stop_budget_rad_s2)
        return dict(
            v0_max_abs_rad_s=v0_max_abs,
            stop_ramp_s=self.stop_ramp_s,
            peak_decel_rad_s2=peak,
            budget_rad_s2=self.a_stop_budget_rad_s2,
            budget_used_fraction=(peak / self.a_stop_budget_rad_s2
                                  if self.a_stop_budget_rad_s2 else float("inf")),
            fraction_of_acc_convention=peak / JOINT_ACC_CONVENTION_RAD_S2,
            required_ramp_s=need,
            ramp_margin_s=self.stop_ramp_s - need,
            stop_distance_rad=abs(brake_distance_rad(v0_max_abs, self.stop_ramp_s)),
            ok=peak <= self.a_stop_budget_rad_s2,
        )

    def __post_init__(self) -> None:
        for q in (self.lookahead_s, self.t_policy_sample_s, self.t_chunk_s,
                  self.t_ctrl_s, self.track_horizon_s, self.stop_ramp_s,
                  self.stop_lookahead_s, self.policy_chunk_horizon_s,
                  self.watchdog_tick_s, self.stale_timeout_s):
            if not (q > 0.0):
                raise ConfigRefused(f"{self.name}: non-positive interval {q}")
        if self.t_pub_s is not None and not (self.t_pub_s > 0.0):
            raise ConfigRefused(f"{self.name}: non-positive t_pub_s")
        bad = [i for i in self.inequalities() if not i["ok"]]
        if bad:
            lines = "\n".join(
                f"  {i['tag']}: {i['statement']} FAILS "
                f"({i['lhs']:.6f} vs {i['rhs']:.6f}, slack {i['slack']:+.6f} s)"
                f"\n      why: {i['why']}" for i in bad)
            raise ConfigRefused(
                f"{self.name}: illegal streaming configuration\n{lines}")


# --------------------------------------------------------------------------
# The primary condition matrix (contract section 3).
#
# LABEL COLLISION, RESOLVED EXPLICITLY. The audit names these B0, B1, B2, B3.
# cs04_common.CONDITION_LIST ALREADY defines B0, B0b and B1-B7 with entirely
# different meanings (audit B1 = "rolling publication at 50 Hz"; existing B1 =
# "spacing-sweep anchor, dt = 0.05 s, P = 1.0 s"). Both campaigns live in the
# same directory and would be analysed by the same person, so reusing the
# labels with changed meanings is the more dangerous of the two options.
#
# The primary conditions are therefore S0-S3 and the mapping is recorded here
# and in the contract, so the audit's designations remain traceable:
#
#       audit B0 -> S0      audit B2 -> S2
#       audit B1 -> S1      audit B3 -> S3
#
# Nothing in cs04_common.py is renamed, re-ordered or touched.
# --------------------------------------------------------------------------

AUDIT_LABEL = {"S0": "B0", "S1": "B1", "S2": "B2", "S3": "B3"}

_COMMON = dict(
    lookahead_s=0.100,
    t_policy_sample_s=0.010,
    t_chunk_s=0.250,
    track_horizon_s=0.400,
    stop_ramp_s=0.200,
    stop_lookahead_s=0.020,
    # DERIVED by inequality I13, not chosen: stale_timeout + lookahead +
    # track_horizon = 0.875 s must fit inside it. 1.000 s = 4 x the policy
    # chunk interval, leaving 0.125 s of slack. This is a REQUIREMENT ON THE
    # UPSTREAM POLICY: emitting every 0.250 s is not enough on its own, each
    # chunk must also reach 1.000 s into the future.
    policy_chunk_horizon_s=1.000,
    watchdog_tick_s=0.010,
    stale_timeout_s=0.375,
)

CONDITION_LIST: tuple[StreamConfig, ...] = (
    StreamConfig(name="S0", t_pub_s=None, role=(
        "uninterrupted baseline: ONE message covering the whole motion, no "
        "streaming, no seam. The reference against which every streamed "
        "condition's tracking error and acceleration content is read."),
        **_COMMON),
    StreamConfig(name="S1", t_pub_s=0.020, role=(
        "rolling JointTrajectory publication at 50 Hz"), **_COMMON),
    StreamConfig(name="S2", t_pub_s=0.010, role=(
        "rolling JointTrajectory publication at 100 Hz"), **_COMMON),
    StreamConfig(name="S3", t_pub_s=0.020, role=(
        "deliberate upstream command-source timeout at 50 Hz: the policy "
        "stops emitting mid-motion, the watchdog trips on upstream staleness, "
        "one bounded stop is published, and physical settling is verified "
        "from joint-state feedback"), **_COMMON),
)

CONDITIONS = tuple(c.name for c in CONDITION_LIST)
BY_NAME = {c.name: c for c in CONDITION_LIST}

# S3's scheduled upstream failure, in motion time. Mid-motion on purpose:
# near peak reference velocity, so the brake is exercised at the worst entry
# speed the reference ever offers rather than at a convenient slow moment.
S3_UPSTREAM_STOPS_AT_S = 5.0

VALID_REPS_REQUIRED = C.VALID_REPS_REQUIRED              # 3
MAX_ATTEMPTS_PER_CONDITION = C.MAX_ATTEMPTS_PER_CONDITION


def condition(name: str) -> StreamConfig:
    try:
        return BY_NAME[name]
    except KeyError:
        raise KeyError(
            f"unknown primary condition {name!r}; the primary matrix is "
            f"{CONDITIONS}. B0-B7 are the SUPPLEMENTARY campaign's labels "
            f"(cs04_common.CONDITIONS) and are not valid here.") from None


# --------------------------------------------------------------------------
# Upstream: the policy command source and the buffer that holds it.
# --------------------------------------------------------------------------

@dataclass
class PolicyChunk:
    """One action chunk as a policy would emit it."""
    seq: int
    t0_s: float                      # motion time of waypoint 0
    dt_s: float                      # waypoint spacing
    positions: list[list[float]]
    velocities: list[list[float]]
    ingest_time_s: float = 0.0       # when the ADAPTER received it

    @property
    def n(self) -> int:
        return len(self.positions)

    @property
    def t_end_s(self) -> float:
        return self.t0_s + (self.n - 1) * self.dt_s

    def covers(self, t: float) -> bool:
        return self.t0_s - 1e-12 <= t <= self.t_end_s + 1e-12


class UpstreamBuffer:
    """Holds delivered policy chunks. Newest ingest wins where they overlap.

    `sample()` never extrapolates. Asking for a time the buffer does not cover
    returns None, and the adapter treats that as a horizon-exhaustion trip
    rather than guessing -- an adapter that extrapolates past its data is
    exactly the "indefinitely republish stale commands" failure.
    """

    def __init__(self) -> None:
        self.chunks: list[PolicyChunk] = []
        self.n_ingested = 0

    def ingest(self, chunk: PolicyChunk) -> None:
        self.chunks.append(chunk)
        self.n_ingested += 1

    @property
    def newest_ingest_time_s(self) -> float | None:
        if not self.chunks:
            return None
        return max(c.ingest_time_s for c in self.chunks)

    @property
    def newest_seq(self) -> int | None:
        if not self.chunks:
            return None
        return max(c.seq for c in self.chunks)

    @property
    def coverage_end_s(self) -> float | None:
        """Furthest motion time any delivered chunk reaches."""
        if not self.chunks:
            return None
        return max(c.t_end_s for c in self.chunks)

    def _authoritative(self, t: float) -> PolicyChunk | None:
        best = None
        for c in self.chunks:
            if not c.covers(t):
                continue
            if best is None or c.ingest_time_s > best.ingest_time_s \
                    or (c.ingest_time_s == best.ingest_time_s and c.seq > best.seq):
                best = c
        return best

    def sample(self, t: float) -> tuple[list[float], list[float], int] | None:
        """(positions, velocities, source_seq) at motion time t, or None.

        Linear interpolation between the two bracketing waypoints of the
        most-recently-ingested chunk that covers t. Linear and not cubic on
        purpose: the controller does its own spline interpolation between the
        points it is handed, and a second, different interpolation here would
        put a shape in the commanded path that nothing downstream models.
        """
        c = self._authoritative(t)
        if c is None:
            return None
        k = (t - c.t0_s) / c.dt_s
        i = int(math.floor(k + 1e-9))
        i = max(0, min(c.n - 1, i))
        if i >= c.n - 1:
            return list(c.positions[-1]), list(c.velocities[-1]), c.seq
        f = k - i
        f = min(1.0, max(0.0, f))
        p = [c.positions[i][j] + f * (c.positions[i + 1][j] - c.positions[i][j])
             for j in range(N)]
        v = [c.velocities[i][j] + f * (c.velocities[i + 1][j] - c.velocities[i][j])
             for j in range(N)]
        return p, v, c.seq

    def prune_before(self, t: float) -> int:
        """Drop chunks entirely in the past. Bookkeeping only."""
        keep = [c for c in self.chunks if c.t_end_s >= t]
        dropped = len(self.chunks) - len(keep)
        self.chunks = keep
        return dropped


class ReferencePolicySource:
    """Synthetic policy: emits chunks of the CS0.3/CS0.4 quintic reference.

    This is the command source for S0-S3. It is not a learned policy and does
    not pretend to be: it produces the SAME reference motion the supplementary
    campaign and CS0.3 use, at the policy's chunk cadence and sampling rate, so
    that what the primary matrix measures is the ADAPTER and the CONTROLLER and
    not a policy's own behaviour. Swapping a real policy in later changes only
    where chunks come from, not the adapter or the watchdog.

    `stop_emitting_after_s` is condition S3's deliberate upstream failure. It
    is the ONLY difference between S1/S3 configurations.
    """

    def __init__(self, p0: list[float], cfg: StreamConfig,
                 stop_emitting_after_s: float | None = None) -> None:
        self.p0 = list(p0)
        self.cfg = cfg
        self.stop_emitting_after_s = stop_emitting_after_s
        self.next_seq = 0
        self.emitted: list[PolicyChunk] = []

    def due(self, motion_t: float) -> bool:
        if self.stop_emitting_after_s is not None \
                and motion_t > self.stop_emitting_after_s + 1e-12:
            return False
        return motion_t + 1e-12 >= self.next_seq * self.cfg.t_chunk_s

    def emit(self, motion_t: float, ingest_time_s: float) -> PolicyChunk:
        """Build the chunk due at `motion_t`.

        The chunk starts at the policy's own grid time (seq * t_chunk), not at
        `motion_t`, so a late emission does not shift the policy's time base --
        it just arrives late, which is what the watchdog is there to notice.
        """
        t0 = self.next_seq * self.cfg.t_chunk_s
        dt = self.cfg.t_policy_sample_s
        n = int(round(self.cfg.policy_chunk_horizon_s / dt)) + 1
        pos, vel = [], []
        for i in range(n):
            p, v, _ = reference_state(t0 + i * dt, self.p0)
            pos.append(p)
            vel.append(v)
        ch = PolicyChunk(seq=self.next_seq, t0_s=t0, dt_s=dt,
                         positions=pos, velocities=vel,
                         ingest_time_s=ingest_time_s)
        self.next_seq += 1
        self.emitted.append(ch)
        return ch


# --------------------------------------------------------------------------
# The watchdog.
# --------------------------------------------------------------------------

TRIP_NONE = "OK"
TRIP_UPSTREAM_STALE = "UPSTREAM_STALE"
TRIP_HORIZON_EXHAUSTED = "HORIZON_EXHAUSTED"
TRIP_NO_UPSTREAM = "NO_UPSTREAM_EVER"


@dataclass
class WatchdogVerdict:
    state: str
    now_s: float
    upstream_age_s: float | None
    stale_timeout_s: float
    coverage_margin_s: float | None
    detail: str = ""

    @property
    def tripped(self) -> bool:
        return self.state != TRIP_NONE


class UpstreamWatchdog:
    """Trips on upstream command staleness, independently of publication rate.

    THE INDEPENDENCE IS STRUCTURAL, NOT INCIDENTAL. `tick()` reads exactly
    three things: `now`, the buffer's newest INGEST time, and the buffer's
    coverage end. It has no access to a publication counter, a publication
    interval, or a message history, so it cannot be fooled by an adapter that
    is cheerfully republishing a two-second-old command at 100 Hz.

    It LATCHES. Once tripped it stays tripped; there is no auto-rearm, because
    a command source that went quiet and came back is a fault to be reported
    and decided on, not one to be silently absorbed mid-motion.
    """

    def __init__(self, cfg: StreamConfig) -> None:
        self.cfg = cfg
        self.n_ticks = 0
        self.first_tick_s: float | None = None
        self.last_tick_s: float | None = None
        self.trip: WatchdogVerdict | None = None
        self.armed_at_s: float | None = None

    def arm(self, now_s: float) -> None:
        self.armed_at_s = now_s

    def tick(self, now_s: float, buf: UpstreamBuffer,
             need_coverage_until_s: float) -> WatchdogVerdict:
        self.n_ticks += 1
        if self.first_tick_s is None:
            self.first_tick_s = now_s
        self.last_tick_s = now_s
        if self.trip is not None:
            return self.trip

        newest = buf.newest_ingest_time_s
        cov = buf.coverage_end_s
        margin = None if cov is None else cov - need_coverage_until_s

        if newest is None:
            age = None if self.armed_at_s is None else now_s - self.armed_at_s
            if age is not None and age > self.cfg.stale_timeout_s:
                self.trip = WatchdogVerdict(
                    TRIP_NO_UPSTREAM, now_s, age, self.cfg.stale_timeout_s,
                    margin,
                    f"no upstream chunk ever arrived; {age:.6f} s since arm "
                    f"exceeds {self.cfg.stale_timeout_s:.6f} s")
                return self.trip
            return WatchdogVerdict(TRIP_NONE, now_s, age,
                                   self.cfg.stale_timeout_s, margin,
                                   "waiting for the first upstream chunk")

        age = now_s - newest
        if age > self.cfg.stale_timeout_s:
            self.trip = WatchdogVerdict(
                TRIP_UPSTREAM_STALE, now_s, age, self.cfg.stale_timeout_s,
                margin,
                f"newest upstream chunk is {age:.6f} s old, over the "
                f"{self.cfg.stale_timeout_s:.6f} s staleness timeout")
            return self.trip

        if margin is not None and margin < 0.0:
            self.trip = WatchdogVerdict(
                TRIP_HORIZON_EXHAUSTED, now_s, age, self.cfg.stale_timeout_s,
                margin,
                f"delivered coverage ends {-margin:.6f} s before the first "
                f"point a message would need; the adapter will not extrapolate")
            return self.trip

        return WatchdogVerdict(TRIP_NONE, now_s, age, self.cfg.stale_timeout_s,
                               margin, "upstream fresh")

    def rearm(self) -> None:
        """Clear a latched trip. Caller-only, never automatic."""
        self.trip = None


# --------------------------------------------------------------------------
# Messages and their pre-publication guards.
# --------------------------------------------------------------------------

KIND_TRACK = "TRACK"
KIND_STOP = "STOP"
KIND_WHOLE = "UNINTERRUPTED"


@dataclass
class StreamMessage:
    seq: int
    kind: str
    publish_time_s: float
    points: list[ChunkPoint]
    joint_names: list[str] = field(default_factory=lambda: list(ARM_JOINTS))
    anchor_source: str = ""
    upstream_seqs: list[int] = field(default_factory=list)
    guards: dict = field(default_factory=dict)

    @property
    def n_points(self) -> int:
        return len(self.points)

    @property
    def duration_s(self) -> float:
        return self.points[-1].time_from_start_s if self.points else 0.0


def validate_message(msg: StreamMessage, p0: list[float], cfg: StreamConfig,
                     anchor_pos: list[float] | None,
                     anchor_vel: list[float] | None) -> dict:
    """Every pre-publication guard. Returns measured values AND violations.

    Measured values rather than booleans, so the campaign records what the
    margin actually was on every message instead of "guard passed". A
    non-empty `violations` means the message is REFUSED and never published.
    """
    v: list[str] = []
    pts = msg.points
    bounds = envelope_bounds(p0)
    out: dict = dict(n_points=len(pts), kind=msg.kind)

    if not pts:
        v.append("empty message")
        out["violations"] = v
        return out

    # -- time base: strictly increasing, and the first point where it belongs
    last_t = -1.0
    for i, pt in enumerate(pts):
        if not (pt.time_from_start_s > last_t):
            v.append(f"time_from_start not strictly increasing at point {i}: "
                     f"{pt.time_from_start_s} after {last_t}")
            break
        last_t = pt.time_from_start_s
    out["first_point_tfs_s"] = pts[0].time_from_start_s
    out["last_point_tfs_s"] = pts[-1].time_from_start_s

    want_first = (cfg.stop_lookahead_s if msg.kind == KIND_STOP
                  else (cfg.lookahead_s if msg.kind == KIND_TRACK else None))
    if want_first is not None:
        # A tolerance of one waypoint spacing: the first point lands on the
        # policy's own grid, which need not align with `now` exactly.
        if pts[0].time_from_start_s < want_first - cfg.t_policy_sample_s - 1e-9:
            v.append(f"first point at {pts[0].time_from_start_s:.6f} s is "
                     f"inside the {want_first:.6f} s lookahead")
        out["lookahead_realised_s"] = pts[0].time_from_start_s

    # -- the controller's hard requirement, MEASURED not assumed (CS0.3)
    tail_v = max(abs(x) for x in pts[-1].velocities)
    out["terminal_abs_vel_rad_s"] = tail_v
    if tail_v != 0.0:
        v.append(f"terminal velocity {tail_v!r} is not exactly zero; "
                 f"allow_nonzero_velocity_at_trajectory_end is false and the "
                 f"controller would reject this trajectory outright")

    # -- limits and envelope on every commanded point
    #
    # FINITENESS IS CHECKED EXPLICITLY, FIRST.
    #
    # Every limit below is an inequality, and an inequality against NaN is
    # False, so a NaN SATISFIES a bounds check instead of failing it. Verifying
    # this guard against the task's "the adapter cannot publish invalid or
    # nonfinite trajectories" found that four of the five nonfinite cases were
    # already caught by accident rather than by design:
    #
    #   NaN in a position          caught -- `lo <= nan <= hi` is False, so the
    #                                       envelope check below fires
    #   inf in a position          caught -- |inf| > 2*pi
    #   inf in a velocity          caught -- |inf| > pi
    #   NaN/inf in the LAST point's
    #       velocity               caught -- the terminal `!= 0.0` check above
    #   NaN in a NON-TERMINAL
    #       velocity               NOT CAUGHT: abs(nan) > pi is False, and the
    #                                       brake's monotonicity comparison
    #                                       abs(v[i]) > abs(v[i-1]) + 1e-9 is
    #                                       False too, so it passed every guard
    #
    # OBSERVED by construction, not argued: cs04_stream_wrapper_selftest.py
    # section 2 asserts all five cases, and the last of them failed before this
    # block existed. Relying on a side effect of an envelope comparison to
    # catch a NaN is exactly the kind of accidental coverage that stops holding
    # the moment an envelope is widened, so the check is now explicit and
    # independent of every bound.
    n_nonfinite = 0
    malformed = False
    for i, pt in enumerate(pts):
        if not math.isfinite(pt.time_from_start_s):
            n_nonfinite += 1
            v.append(f"point {i} time_from_start is not finite: "
                     f"{pt.time_from_start_s!r}")
        for j in range(min(N, len(pt.positions))):
            if not math.isfinite(pt.positions[j]):
                n_nonfinite += 1
                v.append(f"point {i} joint {ARM_JOINTS[j]} position is not "
                         f"finite: {pt.positions[j]!r}")
        for j in range(min(N, len(pt.velocities))):
            if not math.isfinite(pt.velocities[j]):
                n_nonfinite += 1
                v.append(f"point {i} joint {ARM_JOINTS[j]} velocity is not "
                         f"finite: {pt.velocities[j]!r}")
        if len(pt.positions) != N or len(pt.velocities) != N:
            n_nonfinite += 1
            malformed = True
            v.append(f"point {i} carries {len(pt.positions)} positions and "
                     f"{len(pt.velocities)} velocities, expected {N} of each")
    out["nonfinite_or_malformed_values"] = n_nonfinite

    # A short array would make the per-joint loops below raise IndexError
    # instead of returning a refusal, and a guard that crashes is a guard that
    # reports nothing. The message is already refused on the violation above,
    # so return it rather than continuing into the bounds checks.
    if malformed:
        out["violations"] = v
        return out

    worst_pos = 0.0
    worst_vel = 0.0
    for i, pt in enumerate(pts):
        for j in range(N):
            p, vv = pt.positions[j], pt.velocities[j]
            worst_pos = max(worst_pos, abs(p))
            worst_vel = max(worst_vel, abs(vv))
            if abs(p) > LIMIT_POS_RAD:
                v.append(f"point {i} joint {ARM_JOINTS[j]} position {p:.6f} "
                         f"exceeds |q| <= {LIMIT_POS_RAD:.6f}")
            if abs(vv) > JOINT_VEL_LIMIT_RAD_S:
                v.append(f"point {i} joint {ARM_JOINTS[j]} velocity {vv:.6f} "
                         f"exceeds the verified {JOINT_VEL_LIMIT_RAD_S:.6f} "
                         f"rad/s joint limit")
            lo, hi = bounds[j]
            if not (lo - 1e-9 <= p <= hi + 1e-9):
                v.append(f"point {i} joint {ARM_JOINTS[j]} position {p:.6f} "
                         f"outside the frozen envelope [{lo:.6f}, {hi:.6f}]")
    out["max_abs_commanded_pos_rad"] = worst_pos
    out["max_abs_commanded_vel_rad_s"] = worst_vel

    # -- the transient no check on the POINTS can see: the adoption blend.
    # Reuses CS0.4's reviewed cubic helpers unchanged.
    if anchor_pos is not None and anchor_vel is not None:
        dt = pts[0].time_from_start_s
        peak_blend_v = 0.0
        peak_blend_a = 0.0
        for j in range(N):
            pv = C.cubic_peak_abs_velocity(anchor_pos[j], anchor_vel[j],
                                           pts[0].positions[j],
                                           pts[0].velocities[j], dt)
            pa = C.cubic_initial_acceleration(anchor_pos[j], anchor_vel[j],
                                              pts[0].positions[j],
                                              pts[0].velocities[j], dt)
            peak_blend_v = max(peak_blend_v, abs(pv))
            peak_blend_a = max(peak_blend_a, abs(pa))
        out["blend_window_s"] = dt
        out["predicted_peak_blend_vel_rad_s"] = peak_blend_v
        out["predicted_blend_initial_acc_rad_s2"] = peak_blend_a
        if peak_blend_v > BLEND_VEL_REFUSE_RAD_S:
            v.append(f"predicted peak blend velocity {peak_blend_v:.6f} rad/s "
                     f"exceeds the {BLEND_VEL_REFUSE_RAD_S:.6f} rad/s refusal")
    else:
        out["blend_window_s"] = None
        out["predicted_peak_blend_vel_rad_s"] = None

    # -- the brake tail: present, bounded, and monotone
    if msg.kind in (KIND_TRACK, KIND_STOP):
        tail = [pt for pt in pts
                if pt.time_from_start_s > pts[-1].time_from_start_s
                - cfg.stop_ramp_s - 1e-9]
        mags = [max(abs(x) for x in pt.velocities) for pt in tail]
        out["brake_tail_points"] = len(tail)
        out["brake_entry_abs_vel_rad_s"] = mags[0] if mags else 0.0
        # PER JOINT, not max-over-joints. An earlier revision compared only
        # the largest speed across the six joints, which cannot see one joint
        # reversing while another still dominates the maximum -- and a
        # single-joint reversal is precisely a direction reversal in the
        # brake. Found by a mutation test that the max-based check passed.
        non_monotone: list[tuple[int, str]] = []
        for i in range(1, len(tail)):
            for j in range(N):
                if abs(tail[i].velocities[j]) \
                        > abs(tail[i - 1].velocities[j]) + 1e-9:
                    non_monotone.append((i, ARM_JOINTS[j]))
        out["brake_non_monotone_points"] = len(non_monotone)
        if non_monotone:
            v.append(f"brake tail speed is not monotonically non-increasing "
                     f"per joint at {non_monotone[:5]}")
        if len(tail) >= 2:
            peak_a = 0.0
            for i in range(1, len(tail)):
                dt_i = tail[i].time_from_start_s - tail[i - 1].time_from_start_s
                if dt_i <= 0:
                    continue
                for j in range(N):
                    peak_a = max(peak_a, abs(
                        (tail[i].velocities[j] - tail[i - 1].velocities[j]) / dt_i))
            out["brake_peak_abs_decel_rad_s2"] = peak_a
            out["brake_budget_rad_s2"] = cfg.a_stop_budget_rad_s2
            if peak_a > cfg.a_stop_budget_rad_s2 + 1e-9:
                v.append(f"brake tail peak deceleration {peak_a:.6f} rad/s^2 "
                         f"exceeds the {cfg.a_stop_budget_rad_s2:.6f} rad/s^2 "
                         f"budget")

    out["violations"] = v
    return out


# --------------------------------------------------------------------------
# The adapter.
# --------------------------------------------------------------------------

STATE_ARMED = "ARMED"
STATE_STREAMING = "STREAMING"
STATE_STOPPING = "STOPPING"
STATE_STOPPED = "STOPPED"


class RollingAdapter:
    """Converts policy chunks into a rolling JointTrajectory publication.

    Driven by `tick(now, motion_t)` called at a FINE cadence -- every control
    period, or at least every `watchdog_tick_s`. The adapter, not the caller,
    owns both schedules:

        publication schedule   every t_pub_s        (None => one message)
        watchdog schedule      every watchdog_tick_s

    Two separate accumulators, so the watchdog's cadence does not change when
    the publication rate does. That is what makes S1 and S2 differ in exactly
    one quantity.

    `ref_state_fn` supplies the anchor the controller will blend FROM. It must
    return the controller's own `reference` (commanded) state, not the measured
    one: open_loop_control is true on this controller (MEASURED, CS0.3 live
    preflight), so it continues from what it last commanded, and CS0.3's
    validated seam model is built on exactly that. Anchoring a stop on
    `feedback` instead would compute the brake from a state the controller is
    not in.

    Lifecycle:

        ARMED      -> armed, no message published yet
        STREAMING  -> publishing TRACK messages on the publication schedule
        STOPPING   -> watchdog has tripped; the single STOP message is due
        STOPPED    -> the STOP message has gone out. NOTHING is published
                      after this, ever, until rearm() is called with fresh
                      upstream data.
    """

    def __init__(self, cfg: StreamConfig, p0: list[float],
                 ref_state_fn=None) -> None:
        self.cfg = cfg
        self.p0 = list(p0)
        self.ref_state_fn = ref_state_fn
        self.buf = UpstreamBuffer()
        self.watchdog = UpstreamWatchdog(cfg)
        self.state = STATE_ARMED
        self.next_seq = 0
        self.published: list[StreamMessage] = []
        self.refused: list[dict] = []
        self.watchdog_log: list[WatchdogVerdict] = []
        self._next_pub_t: float | None = None
        self._next_wd_t: float | None = None
        self._armed_at: float | None = None
        self.trip: WatchdogVerdict | None = None
        self.trip_motion_t: float | None = None
        self.stop_target: list[float] | None = None
        self.last_anchor: tuple[list[float], list[float], str] | None = None

    # ------------------------------------------------------------------ arm
    def arm(self, now_s: float) -> None:
        self._armed_at = now_s
        self._next_pub_t = now_s
        self._next_wd_t = now_s
        self.watchdog.arm(now_s)
        self.state = STATE_ARMED

    def rearm(self, now_s: float) -> None:
        """Explicit, caller-only recovery. Never called from tick()."""
        self.watchdog.rearm()
        self.trip = None
        self.state = STATE_ARMED
        self._next_pub_t = now_s
        self._next_wd_t = now_s

    def ingest(self, chunk: PolicyChunk) -> None:
        self.buf.ingest(chunk)

    # --------------------------------------------------------------- anchor
    def _anchor(self, motion_t: float) -> tuple[list[float], list[float], str]:
        """The state the controller will blend FROM, and where it came from.

        Preference order, with the source RECORDED on every message so a
        degraded anchor is visible in the evidence instead of silent:
          1. the controller's own `reference` (commanded) state  -- correct
          2. the upstream policy's value at `motion_t`           -- degraded
          3. the analytic reference at `motion_t`                -- last resort
        """
        if self.ref_state_fn is not None:
            got = self.ref_state_fn()
            if got is not None:
                pos, vel = got
                if pos is not None and len(pos) == N:
                    if vel is None or len(vel) != N:
                        vel = [0.0] * N
                    return list(pos), list(vel), "controller_reference"
        s = self.buf.sample(motion_t)
        if s is not None:
            return list(s[0]), list(s[1]), "upstream_sample_DEGRADED"
        pos, vel, _ = reference_state(motion_t, self.p0)
        return list(pos), list(vel), "analytic_reference_LAST_RESORT"

    # -------------------------------------------------------------- builders
    def build_track_message(self, now_s: float, motion_t: float) -> StreamMessage:
        """A rolling TRACK message: lookahead gap, policy span, brake tail."""
        cfg = self.cfg
        dt = cfg.t_policy_sample_s
        t_first = motion_t + cfg.lookahead_s
        t_last = motion_t + cfg.lookahead_s + cfg.track_horizon_s
        n = int(round(cfg.track_horizon_s / dt)) + 1

        pts: list[ChunkPoint] = []
        seqs: set[int] = set()
        for i in range(n):
            t_i = t_first + i * dt
            s = self.buf.sample(t_i)
            if s is None:
                raise MessageRefused(
                    f"upstream does not cover motion time {t_i:.6f} s "
                    f"(coverage ends at {self.buf.coverage_end_s}); the "
                    f"adapter does not extrapolate")
            p, vv, seq = s
            seqs.add(seq)
            pts.append(ChunkPoint(time_from_start_s=cfg.lookahead_s + i * dt,
                                  positions=p, velocities=vv))

        # the passive stop tail: brake from the last policy point
        tail = brake_points(pts[-1].positions, pts[-1].velocities,
                            pts[-1].time_from_start_s, cfg.stop_ramp_s, dt)
        pts.extend(tail)
        _ = t_last
        return StreamMessage(seq=self.next_seq, kind=KIND_TRACK,
                             publish_time_s=now_s, points=pts,
                             upstream_seqs=sorted(seqs))

    def build_whole_message(self, now_s: float) -> StreamMessage:
        """S0: one message, the whole motion, no streaming and no seam.

        SAME TIME CONVENTION AS THE STREAMED CONDITIONS, deliberately. In a
        TRACK message the point at time_from_start tau carries the policy value
        for motion time tau, so S0 does the same: it starts at tau = lookahead
        rather than placing motion time 0 at tau = lookahead. Had S0 instead
        shifted the whole motion by the lookahead, every streamed condition
        would appear to lead its own baseline by exactly 0.100 s, and the
        tracking-error comparison that S0 exists to provide would be measuring
        that bookkeeping offset rather than the streaming architecture.

        The first 0.100 s is covered by the controller blending from the homed
        posture P0 to the reference at tau = lookahead. The quintic is flat at
        its start (s(0.01) = 9.99e-6), so that first point sits 3.5e-6 rad from
        P0 on the largest-displacement joint -- a blend over nothing.
        """
        cfg = self.cfg
        dt = cfg.t_policy_sample_s
        n = int(round((MOTION_T_S - cfg.lookahead_s) / dt)) + 1
        pts: list[ChunkPoint] = []
        for i in range(n):
            t_i = cfg.lookahead_s + i * dt
            p, vv, _ = reference_state(t_i, self.p0)
            pts.append(ChunkPoint(time_from_start_s=t_i,
                                  positions=p, velocities=vv))
        # The reference already ends at rest (s'=s''=0 at tau=1), so the
        # terminal zero is the reference's own value, not an imposed brake.
        pts[-1] = ChunkPoint(time_from_start_s=pts[-1].time_from_start_s,
                             positions=pts[-1].positions,
                             velocities=[0.0] * N)
        return StreamMessage(seq=self.next_seq, kind=KIND_WHOLE,
                             publish_time_s=now_s, points=pts)

    def build_stop_message(self, now_s: float, motion_t: float) -> StreamMessage:
        """The ONE bounded active stop. Anchored on the commanded state.

        The brake does not start at the anchor: it starts one `stop_lookahead`
        later, at the state reached by CONTINUING the current velocity through
        that lookahead. That keeps the adoption seam free of a velocity or
        acceleration step (the brake's g'(0)=1, g''(0)=0), at the cost of a
        bounded extra 0.020 s of travel, which is accounted for in the stop
        distance reported below.
        """
        cfg = self.cfg
        pos, vel, src = self._anchor(motion_t)
        self.last_anchor = (pos, vel, src)
        p_brake = [pos[j] + vel[j] * cfg.stop_lookahead_s for j in range(N)]
        pts = [ChunkPoint(time_from_start_s=cfg.stop_lookahead_s,
                          positions=p_brake, velocities=list(vel))]
        pts.extend(brake_points(p_brake, vel, cfg.stop_lookahead_s,
                                cfg.stop_ramp_s, cfg.t_policy_sample_s))
        self.stop_target = list(pts[-1].positions)
        return StreamMessage(seq=self.next_seq, kind=KIND_STOP,
                             publish_time_s=now_s, points=pts,
                             anchor_source=src)

    # ------------------------------------------------------------------ tick
    def tick(self, now_s: float, motion_t: float) -> StreamMessage | None:
        """Advance both schedules. Returns a message to publish, or None.

        At most one message per call. The watchdog is evaluated BEFORE the
        publication decision, so a tripped adapter cannot emit one more stale
        TRACK message on its way down.
        """
        cfg = self.cfg
        if self._armed_at is None:
            raise RuntimeError("arm() before tick()")

        # ---- watchdog, on its OWN cadence --------------------------------
        if self.state in (STATE_ARMED, STATE_STREAMING):
            while self._next_wd_t is not None and now_s + 1e-12 >= self._next_wd_t:
                # The coverage the NEXT message will actually need, which is
                # the end of its policy span -- not just its first point. An
                # earlier revision of this module asked only for
                # motion_t + lookahead here, and driving S3 offline showed the
                # consequence directly: the build refused six consecutive
                # publication slots for want of coverage while the watchdog
                # still read "upstream fresh", so the adapter published nothing
                # for 0.120 s before tripping. Observed, not theorised.
                need = motion_t + cfg.lookahead_s + cfg.track_horizon_s
                verdict = self.watchdog.tick(self._next_wd_t, self.buf, need)
                self.watchdog_log.append(verdict)
                self._next_wd_t += cfg.watchdog_tick_s
                if verdict.tripped:
                    self.trip = verdict
                    self.trip_motion_t = motion_t
                    self.state = STATE_STOPPING
                    break

        # ---- the single bounded stop -------------------------------------
        if self.state == STATE_STOPPING:
            msg = self.build_stop_message(now_s, motion_t)
            self._emit(msg, motion_t)
            self.state = STATE_STOPPED
            return msg

        if self.state == STATE_STOPPED:
            return None   # nothing is EVER published after the stop

        # ---- publication, on its own cadence -----------------------------
        if not cfg.streamed:
            if self.published:
                return None
            if self.buf.n_ingested == 0 and self.state == STATE_ARMED:
                pass   # S0 builds from the analytic reference, not the buffer
            msg = self.build_whole_message(now_s)
            self._emit(msg, motion_t)
            self.state = STATE_STREAMING
            return msg

        if self._next_pub_t is None or now_s + 1e-12 < self._next_pub_t:
            return None
        # Never silently accumulate a backlog of missed publication slots:
        # advance to the next slot in the future and RECORD the skip.
        skipped = 0
        while now_s + 1e-12 >= self._next_pub_t + cfg.t_pub_s:
            self._next_pub_t += cfg.t_pub_s
            skipped += 1
        slot = self._next_pub_t
        self._next_pub_t += cfg.t_pub_s

        try:
            msg = self.build_track_message(now_s, motion_t)
        except MessageRefused as e:
            # Defence in depth. With I13 satisfied the watchdog trips on
            # staleness before this path can be reached, so arriving here means
            # an assumption about upstream coverage was wrong. The adapter must
            # not respond by quietly publishing nothing: a publication slot
            # that produces no message is indistinguishable, from the
            # controller's side, from an adapter that has died. Escalate to the
            # same bounded stop the watchdog would have commanded.
            self.refused.append(dict(now_s=now_s, motion_t=motion_t,
                                     reason=str(e), stage="build"))
            verdict = WatchdogVerdict(
                TRIP_HORIZON_EXHAUSTED, now_s,
                None if self.buf.newest_ingest_time_s is None
                else now_s - self.buf.newest_ingest_time_s,
                cfg.stale_timeout_s, None,
                f"message build refused for want of upstream coverage: {e}")
            self.watchdog.trip = verdict
            self.watchdog_log.append(verdict)
            self.trip = verdict
            self.trip_motion_t = motion_t
            stop = self.build_stop_message(now_s, motion_t)
            self._emit(stop, motion_t)
            self.state = STATE_STOPPED
            return stop
        msg.guards["slot_s"] = slot
        msg.guards["slot_error_s"] = now_s - slot
        msg.guards["skipped_slots"] = skipped
        self._emit(msg, motion_t)
        self.state = STATE_STREAMING
        return msg

    def _emit(self, msg: StreamMessage, motion_t: float) -> None:
        anchor = self.last_anchor if msg.kind == KIND_STOP else None
        if anchor is None:
            a_pos, a_vel, a_src = self._anchor(motion_t)
        else:
            a_pos, a_vel, a_src = anchor
        msg.anchor_source = a_src
        g = validate_message(msg, self.p0, self.cfg, a_pos, a_vel)
        msg.guards.update(g)
        if g["violations"]:
            self.refused.append(dict(now_s=msg.publish_time_s,
                                     motion_t=motion_t, kind=msg.kind,
                                     reason="; ".join(g["violations"]),
                                     stage="guard", guards=g))
            raise MessageRefused(
                f"{self.cfg.name}: message seq {msg.seq} ({msg.kind}) refused "
                f"before publication: " + "; ".join(g["violations"]))
        self.next_seq += 1
        self.published.append(msg)

    # ------------------------------------------------------------- reporting
    def summary(self) -> dict:
        return dict(
            condition=self.cfg.name,
            audit_label=AUDIT_LABEL.get(self.cfg.name),
            state=self.state,
            n_published=len(self.published),
            n_track=sum(1 for m in self.published if m.kind == KIND_TRACK),
            n_stop=sum(1 for m in self.published if m.kind == KIND_STOP),
            n_whole=sum(1 for m in self.published if m.kind == KIND_WHOLE),
            n_refused=len(self.refused),
            refused=self.refused,
            n_watchdog_ticks=self.watchdog.n_ticks,
            n_upstream_chunks=self.buf.n_ingested,
            tripped=self.trip is not None,
            trip_state=None if self.trip is None else self.trip.state,
            trip_now_s=None if self.trip is None else self.trip.now_s,
            trip_motion_t_s=self.trip_motion_t,
            trip_upstream_age_s=None if self.trip is None else self.trip.upstream_age_s,
            trip_detail=None if self.trip is None else self.trip.detail,
            stop_target_rad=self.stop_target,
            anchor_source_last=None if self.last_anchor is None else self.last_anchor[2],
        )


# --------------------------------------------------------------------------
# Streaming-rate selection rule (contract section 5.4, audit item 7).
# --------------------------------------------------------------------------

# A DELIBERATELY SELECTED EXPERIMENTAL THRESHOLD -- not a measurement.
#
# This distinction is load-bearing and was corrected deliberately, so state it
# plainly. CS0.3 MEASURED a 4.08 rad/s^2 artefact floor on condition A0, its
# UNINTERRUPTED baseline (CS03_RESULTS.md section 1 finding 6, section 5.3).
# That number is a property of CS0.3's own differentiation and telemetry: it
# is the acceleration CS0.3 could not see past even with no seam present.
#
# Here the SAME NUMERIC VALUE is used for a different purpose: as the
# admissibility threshold on seam acceleration in the streaming-rate selection
# rule. That is a CHOICE, made before any CS0.4 run, and it is the choice --
# not the measurement -- that this constant encodes.
#
# Why it was chosen: a streamed condition whose seam acceleration sits at or
# below the floor of what the baseline measurement could resolve cannot be
# distinguished from the uninterrupted baseline BY THIS TELEMETRY. Selecting
# that value makes the rule's meaning "indistinguishable from no seam, at the
# resolution available", which is the strongest claim the instrument supports.
#
# What must NOT be inferred from it:
#   - It is NOT a physical or controller limit. Nothing says 4.08 rad/s^2 is
#     safe and 4.09 is not.
#   - It is NOT a CS0.4 measurement, and a CS0.4 result at or below it is not
#     "within the artefact floor" -- CS0.4's own artefact floor has not been
#     measured and may differ, because the streaming campaign samples at a
#     different publication rate.
#   - Passing it does NOT mean the seam is absent. It means the seam is below
#     this instrument's resolution.
#   - A measured value above it is a REPORTABLE OUTCOME against a chosen
#     threshold, not proof of a defect -- and not a reason to move the
#     threshold after the fact.
RATE_RULE_MAX_SEAM_ACC_RAD_S2 = 4.08
RATE_RULE_MAX_SEAM_ACC_IS_MEASURED = False   # SELECTED threshold, see above
RATE_RULE_MAX_SEAM_ACC_VALUE_SOURCE = (
    "numeric value carried over from CS0.3's measured A0 artefact floor "
    "(CS03_RESULTS.md section 1 finding 6, section 5.3); its ROLE here is a "
    "deliberately selected pre-run admissibility threshold, not a measurement "
    "of CS0.4 and not a limit")
RATE_RULE_MAX_TRACKING_ERR_RAD = 0.02  # 13% of the 0.15 rad abort; 3.4x
                                       # CS0.3's measured 0.0058 rad worst case
RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS = 4.0


def select_streaming_rate(per_condition: dict) -> dict:
    """Pick the production streaming rate FROM THE MEASURED DATA, by rule.

    `per_condition` maps a condition name to measured values:
        jitter_p99_s, max_seam_abs_acc_rad_s2, max_tracking_err_rad, valid

    The rule, fixed before any run so it cannot be chosen to suit the answer:

      A rate is ADMISSIBLE if, over its valid repetitions,
        1. publish jitter p99          <= cfg.jitter_tolerance_s()
        2. max |seam acceleration|     <= the CS0.3 A0 artefact floor
        3. max tracking error          <= 0.02 rad
        4. lookahead                   >= 4 publication intervals

      Among admissible rates, SELECT THE LOWEST. Lower is preferred because
      every publication is a replacement and therefore a seam: the lowest
      admissible rate buys the same tracking with the fewest blends, the most
      jitter headroom, and the most CPU headroom. A higher rate is selected
      only if it is the only admissible one.

      If no rate is admissible, the rule returns NO SELECTION. That is a
      reportable outcome, not a reason to relax a threshold after the fact.
    """
    rows = []
    for name in ("S1", "S2"):
        cfg = BY_NAME[name]
        m = per_condition.get(name)
        if m is None or not m.get("valid", False):
            rows.append(dict(condition=name, admissible=False,
                             reasons=["no valid data"]))
            continue
        reasons = []
        jt = cfg.jitter_tolerance_s()
        if m["jitter_p99_s"] > jt:
            reasons.append(f"jitter p99 {m['jitter_p99_s']:.6f} s > {jt:.6f} s")
        if m["max_seam_abs_acc_rad_s2"] > RATE_RULE_MAX_SEAM_ACC_RAD_S2:
            reasons.append(
                f"seam acc {m['max_seam_abs_acc_rad_s2']:.4f} > "
                f"{RATE_RULE_MAX_SEAM_ACC_RAD_S2:.4f} rad/s^2")
        if m["max_tracking_err_rad"] > RATE_RULE_MAX_TRACKING_ERR_RAD:
            reasons.append(
                f"tracking err {m['max_tracking_err_rad']:.6f} > "
                f"{RATE_RULE_MAX_TRACKING_ERR_RAD:.6f} rad")
        li = cfg.lookahead_in_pub_intervals
        if li is None or li < RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS:
            reasons.append(f"lookahead {li} pub intervals < "
                           f"{RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS}")
        rows.append(dict(condition=name, admissible=not reasons,
                         reasons=reasons, pub_rate_hz=cfg.pub_rate_hz,
                         t_pub_s=cfg.t_pub_s))

    adm = [r for r in rows if r["admissible"]]
    selected = min(adm, key=lambda r: r["pub_rate_hz"])["condition"] if adm else None
    return dict(rule="lowest admissible publication rate",
                threshold_provenance=dict(
                    max_seam_abs_acc_rad_s2=dict(
                        value=RATE_RULE_MAX_SEAM_ACC_RAD_S2,
                        is_measured=RATE_RULE_MAX_SEAM_ACC_IS_MEASURED,
                        kind="deliberately selected experimental threshold",
                        source=RATE_RULE_MAX_SEAM_ACC_VALUE_SOURCE)),
                thresholds=dict(
                    max_seam_abs_acc_rad_s2=RATE_RULE_MAX_SEAM_ACC_RAD_S2,
                    max_tracking_err_rad=RATE_RULE_MAX_TRACKING_ERR_RAD,
                    min_lookahead_pub_intervals=RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS),
                candidates=rows, selected=selected,
                note=("NO SELECTION is a reportable outcome; no threshold is "
                      "relaxed after seeing the data"))


# --------------------------------------------------------------------------
# Contract snapshot: what a run must record about its own configuration.
# --------------------------------------------------------------------------

def contract_snapshot(cfg: StreamConfig) -> dict:
    """Everything a reader needs to reconstruct the condition, as data."""
    peak_v = max(C.reference_peaks()["peak_abs_vel_rad_s"])
    return dict(
        NOT_A_MEASUREMENT=("every number here is a configured value or an "
                           "advance prediction; none of it is measured"),
        contract="docs/chunk_safety/CS04_STREAMING_CONTRACT.md",
        condition=cfg.name,
        audit_label=AUDIT_LABEL.get(cfg.name),
        role=cfg.role,
        intervals=dict(
            controller_update_interval_s=cfg.t_ctrl_s,
            policy_sampling_interval_s=cfg.t_policy_sample_s,
            waypoint_spacing_s=cfg.t_policy_sample_s,
            policy_chunk_generation_interval_s=cfg.t_chunk_s,
            trajectory_publication_interval_s=cfg.t_pub_s,
            trajectory_lookahead_s=cfg.lookahead_s,
        ),
        derived=dict(
            blend_window_s=cfg.blend_window_s,
            blend_window_is=("THE LOOKAHEAD, not the waypoint spacing"),
            track_horizon_s=cfg.track_horizon_s,
            stop_ramp_s=cfg.stop_ramp_s,
            stop_lookahead_s=cfg.stop_lookahead_s,
            policy_chunk_horizon_s=cfg.policy_chunk_horizon_s,
            message_duration_s=cfg.message_duration_s,
            lookahead_in_pub_intervals=cfg.lookahead_in_pub_intervals,
            passive_stop_begins_after_last_publication_s=cfg.passive_stop_begins_s,
            active_stop_complete_after_last_ingest_s=cfg.active_stop_complete_s,
        ),
        watchdog=dict(
            tick_s=cfg.watchdog_tick_s,
            stale_timeout_s=cfg.stale_timeout_s,
            keyed_on=("upstream ingest age and delivered coverage only; never "
                      "on publication count or publication interval"),
            latching=True, auto_rearm=False,
            stop_messages_on_trip=1,
        ),
        guards=dict(
            joint_vel_limit_rad_s=JOINT_VEL_LIMIT_RAD_S,
            joint_acc_convention_rad_s2=JOINT_ACC_CONVENTION_RAD_S2,
            joint_acc_convention_is_measured=False,
            brake_budget_rad_s2=cfg.a_stop_budget_rad_s2,
            abort_meas_vel_rad_s=cfg.abort_meas_vel_rad_s,
            abort_ref_vel_rad_s=cfg.abort_ref_vel_rad_s,
            abort_vel_arms=["measured joint_states.velocity",
                            "controller reference.velocities"],
            abort_meas_vel_backstop_rad_s=ABORT_MEAS_VEL_BACKSTOP_RAD_S,
            abort_tracking_err_rad=ABORT_TRACKING_ERR_RAD,
            blend_vel_refuse_rad_s=BLEND_VEL_REFUSE_RAD_S,
            jitter_tolerance_s=cfg.jitter_tolerance_s(),
        ),
        inequalities=cfg.inequalities(),
        brake_budget_at_peak_reference=cfg.brake_budget(peak_v),
        reference=dict(motion_T_s=MOTION_T_S,
                       peak_abs_vel_rad_s=peak_v,
                       delta_rad=list(C.DELTA)),
    )


if __name__ == "__main__":
    import json
    print(json.dumps({c.name: contract_snapshot(c) for c in CONDITION_LIST},
                     indent=2, sort_keys=True))
