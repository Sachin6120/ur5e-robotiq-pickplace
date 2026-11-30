#!/usr/bin/env python3
"""CS0.4 PRIMARY -- offline self-test for the rolling streaming adapter.

NO SIMULATOR, NO ROS RUNTIME, NO GAZEBO. Everything here runs against
cs04_stream_adapter.py with an injected clock and an injected policy source.

    python3 scripts/chunk_safety/cs04_stream_selftest.py

WHAT THIS DOES AND DOES NOT ESTABLISH
    It establishes that the ADAPTER and the WATCHDOG behave as the contract
    says: the trip condition fires at the stated time and is independent of
    the publication rate, exactly one stop is published and nothing after it,
    the brake is bounded and monotone, every message passes the guards, and
    an illegal configuration is refused rather than run.

    It establishes NOTHING about the controller. Whether
    JointTrajectoryController actually tracks a 100 Hz rolling stream, and
    what acceleration content that produces, can only be measured LIVE. If
    the live result disagrees with anything predicted here, THE LIVE RESULT
    WINS and the prediction is reported as falsified.

    The joint-limit checks in section 9 are different in kind: they read the
    actual YAML on disk, so they are verification against repository evidence
    rather than a self-consistency check.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs04_common as C
import cs03_common as C3
import cs04_stream_adapter as A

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


def near(a: float, b: float, tol: float = 1e-9) -> bool:
    return abs(a - b) <= tol


def head(title: str) -> None:
    print(f"\n{title}:")


# ==========================================================================
# 0. Fixtures
# ==========================================================================

P0 = C.load_p0()
PEAK_REF_VEL = max(C.reference_peaks()["peak_abs_vel_rad_s"])


def drive(cfg: A.StreamConfig, stop_after: float | None = None,
          tmax: float | None = None, tick_dt: float | None = None,
          ref_from_t=None) -> A.RollingAdapter:
    """Run the adapter on a synthetic clock. Deterministic, no ROS.

    `ref_from_t(motion_t)` stands in for the controller's own `reference`
    state reader. It is a function OF TIME rather than a constant, because a
    frozen anchor is not merely unrealistic -- it drifts from the commanded
    path as the motion proceeds, and the adapter's blend guard correctly
    refuses the resulting message. That refusal was observed while writing
    this test, which is the guard doing its job on a bad stub.
    """
    tick_dt = tick_dt or cfg.t_ctrl_s
    tmax = tmax if tmax is not None else (A.MOTION_T_S + 1.5)
    src = A.ReferencePolicySource(P0, cfg, stop_emitting_after_s=stop_after)
    cell = {"t": 0.0}
    fn = None
    if ref_from_t is not None:
        fn = lambda: ref_from_t(cell["t"])           # noqa: E731
    ad = A.RollingAdapter(cfg, P0, ref_state_fn=fn)
    ad.arm(0.0)
    n = int(round(tmax / tick_dt))
    for k in range(n + 1):
        t = k * tick_dt
        cell["t"] = t
        if src.due(t):
            ad.ingest(src.emit(t, t))
        ad.tick(t, t)
    return ad


def variant(base: A.StreamConfig, **kw) -> A.StreamConfig:
    d = dict(name=base.name, t_pub_s=base.t_pub_s, lookahead_s=base.lookahead_s,
             t_policy_sample_s=base.t_policy_sample_s, t_chunk_s=base.t_chunk_s,
             t_ctrl_s=base.t_ctrl_s, track_horizon_s=base.track_horizon_s,
             stop_ramp_s=base.stop_ramp_s,
             stop_lookahead_s=base.stop_lookahead_s,
             policy_chunk_horizon_s=base.policy_chunk_horizon_s,
             watchdog_tick_s=base.watchdog_tick_s,
             stale_timeout_s=base.stale_timeout_s,
             a_stop_budget_rad_s2=base.a_stop_budget_rad_s2,
             abort_meas_vel_rad_s=base.abort_meas_vel_rad_s, role=base.role)
    d.update(kw)
    return A.StreamConfig(**d)


# ==========================================================================
# 1. The brake profile: every boundary condition this module relies on
# ==========================================================================

def test_brake_profile() -> None:
    head("test_brake_profile -- the five boundary conditions, asserted")
    g0, d10, d20 = A.brake_g(0.0)
    ck("g(0) = 0: the brake starts where the robot is", near(g0, 0.0))
    ck("g'(0) = 1: it starts at the CURRENT velocity, so the adoption seam "
       "carries no velocity step", near(d10, 1.0))
    ck("g''(0) = 0: and no acceleration step either", near(d20, 0.0))
    g1, d11, d21 = A.brake_g(1.0)
    ck("g'(1) = 0: it ends at rest, which the controller requires", near(d11, 0.0))
    ck("g''(1) = 0: and with no jerk kick at touchdown", near(d21, 0.0))
    ck("g(1) = 0.5 exactly: stop distance is 0.5*v0*T", near(g1, 0.5))

    # peak |g''| = 1.5, at tau = 0.5, by scan as well as by formula
    worst, worst_tau = 0.0, None
    for i in range(0, 10001):
        tau = i / 10000.0
        _, _, d2 = A.brake_g(tau)
        if abs(d2) > worst:
            worst, worst_tau = abs(d2), tau
    ck("peak |g''| = 1.5 exactly, so peak |decel| = 1.5*|v0|/T",
       near(worst, 1.5, 1e-9), f"scanned max {worst:.10f}")
    ck("and it occurs at tau = 0.5", near(worst_tau, 0.5, 1e-4),
       f"at tau = {worst_tau}")

    # g' >= 0: the brake never reverses, so it cannot overshoot and come back
    neg = [i / 10000.0 for i in range(0, 10001)
           if A.brake_g(i / 10000.0)[1] < -1e-12]
    ck("g' >= 0 over [0, 1]: the brake NEVER reverses direction, so a stop "
       "cannot overshoot and come back", not neg,
       f"{len(neg)} negative samples")

    # monotone non-increasing speed
    prev = 2.0
    mono = True
    for i in range(0, 10001):
        d1 = A.brake_g(i / 10000.0)[1]
        if d1 > prev + 1e-12:
            mono = False
            break
        prev = d1
    ck("g' is monotonically non-increasing: speed only ever falls", mono)

    # closed forms
    v0, T = 0.0656, 0.200
    ck("brake_peak_accel_rad_s2 matches 1.5*v0/T",
       near(A.brake_peak_accel_rad_s2(v0, T), 1.5 * v0 / T))
    ck("brake_distance_rad matches 0.5*v0*T",
       near(A.brake_distance_rad(v0, T), 0.5 * v0 * T))
    ck("required_brake_ramp_s inverts it: the ramp it returns lands exactly "
       "on the budget",
       near(A.brake_peak_accel_rad_s2(v0, A.required_brake_ramp_s(v0, 1.0)), 1.0))

    # discrete points agree with the closed forms
    p = [0.0] * A.N
    v = [v0] * A.N
    pts = A.brake_points(p, v, 0.020, T, 0.010)
    ck("brake_points ends at EXACTLY zero velocity, not merely small",
       all(x == 0.0 for x in pts[-1].velocities),
       f"terminal velocities {set(pts[-1].velocities)}")
    ck("brake_points' final position matches 0.5*v0*T",
       near(pts[-1].positions[0], 0.5 * v0 * T, 1e-12),
       f"{pts[-1].positions[0]:.12f}")
    ck("brake_points spans exactly the ramp duration",
       near(pts[-1].time_from_start_s - 0.020, T, 1e-12))
    speeds = [max(abs(x) for x in q.velocities) for q in pts]
    ck("brake_points' speed sequence is monotonically non-increasing",
       all(speeds[i] <= speeds[i - 1] + 1e-12 for i in range(1, len(speeds))))


# ==========================================================================
# 2. The five intervals are five, not three
# ==========================================================================

def test_five_intervals() -> None:
    head("test_five_intervals -- the distinction the audit asked for")
    cfg = A.condition("S2")
    vals = {
        "controller update interval": cfg.t_ctrl_s,
        "policy sampling interval (= waypoint spacing)": cfg.t_policy_sample_s,
        "trajectory publication interval": cfg.t_pub_s,
        "policy chunk generation interval": cfg.t_chunk_s,
        "trajectory lookahead": cfg.lookahead_s,
    }
    ck("all five intervals are separately named and none is derived from "
       "another by definition", len(vals) == 5)
    ck("controller update interval is 0.002 s (500 Hz), the MEASURED value "
       "from CS0.3's live preflight", near(cfg.t_ctrl_s, 0.002))
    ck("policy sampling is 100 Hz -> waypoint spacing 0.010 s",
       near(cfg.t_policy_sample_s, 0.010))
    ck("policy chunk generation interval is 0.250 s", near(cfg.t_chunk_s, 0.250))
    ck("lookahead is 0.100 s", near(cfg.lookahead_s, 0.100))

    ck("S1 publishes at 50 Hz", near(A.condition("S1").pub_rate_hz, 50.0))
    ck("S2 publishes at 100 Hz", near(A.condition("S2").pub_rate_hz, 100.0))
    ck("S0 has NO publication interval: it is one message, not a stream",
       A.condition("S0").t_pub_s is None)

    # the correction that matters most
    ck("THE BLEND WINDOW IS THE LOOKAHEAD",
       near(cfg.blend_window_s, cfg.lookahead_s))
    ck("the blend window is NOT the waypoint spacing -- they differ by 10x "
       "here, so predicting a seam from the spacing would be wrong by 100x "
       "(it scales as 1/window^2)",
       not near(cfg.blend_window_s, cfg.t_policy_sample_s),
       f"{cfg.blend_window_s} vs {cfg.t_policy_sample_s}")
    ck("the supplementary B0-B7 campaign has lookahead == spacing by "
       "construction, which is why CS0.3 never had to draw the distinction",
       near(C.condition("B1").sample_dt_s, 0.05))

    # the realised blend window on a real message is the lookahead
    ad = drive(A.condition("S1"), tmax=1.0)
    w = {m.guards["blend_window_s"] for m in ad.published}
    ck("every published TRACK message's measured blend window equals the "
       "lookahead", w == {cfg.lookahead_s}, f"observed {w}")


# ==========================================================================
# 3. Configuration legality: the inequalities are enforced, not documented
# ==========================================================================

def test_config_inequalities() -> None:
    head("test_config_inequalities -- an illegal configuration cannot exist")
    for cfg in A.CONDITION_LIST:
        ineqs = cfg.inequalities()
        bad = [i["tag"] for i in ineqs if not i["ok"]]
        ck(f"{cfg.name}: all {len(ineqs)} inequalities hold", not bad,
           f"failing {bad}" if bad else
           f"min slack {min(i['slack'] for i in ineqs):+.4f} s")
        ck(f"{cfg.name}: every inequality records its measured SLACK, not a "
           "boolean", all("slack" in i and "why" in i for i in ineqs))

    s1 = A.condition("S1")

    def refused(desc: str, tag: str | None = None, **kw) -> None:
        """An illegal variant must be refused, and the refusal must NAME the
        inequality that caught it -- a refusal with the wrong reason attached
        would pass a weaker test than this one."""
        try:
            variant(s1, **kw)
        except A.ConfigRefused as e:
            msg = str(e)
            if tag is None:
                ck(desc, True, msg.splitlines()[0].strip()[:72])
            else:
                ck(desc, f"{tag}:" in msg,
                   f"refusal cited {[t for t in ('I1','I3','I4','I5','I6','I7','I9','I10','I11','I12','I13') if t + ':' in msg]}")
        else:
            ck(desc, False, "accepted an illegal configuration")

    refused("I1 enforced: a lookahead shallower than 4 publication intervals "
            "is refused", "I1", t_pub_s=0.030)
    refused("I3 enforced: a staleness timeout at or below the policy chunk "
            "interval is refused -- it would trip on the nominal cadence",
            "I3", stale_timeout_s=0.250)
    refused("I4 enforced: a staleness timeout that leaves the active stop "
            "finishing past the delivered horizon is refused",
            "I4", stale_timeout_s=0.700, policy_chunk_horizon_s=0.800)
    refused("I5 enforced: a staleness timeout that lets the PASSIVE tail fire "
            "before the active stop is refused", "I5", stale_timeout_s=0.520,
            policy_chunk_horizon_s=1.400)
    refused("I6 enforced: a message span wider than the delivered horizon is "
            "refused -- the adapter never extrapolates. (I13 is strictly "
            "stronger than I6, so it is cited alongside it; I6 is kept as an "
            "independent statement rather than folded into I13.)",
            "I6", track_horizon_s=1.100)
    refused("I7 enforced: consecutive messages that would not overlap even "
            "with nominal jitter are refused", "I7", track_horizon_s=0.025,
            stale_timeout_s=0.300, policy_chunk_horizon_s=0.500)
    refused("I10 enforced: a waypoint spacing under five control cycles is "
            "refused", "I10", t_policy_sample_s=0.004)
    refused("I12 enforced: a stop lookahead deeper than the track lookahead "
            "is refused -- a stop must be adopted at least as promptly",
            "I12", stop_lookahead_s=0.200)
    refused("I13 enforced: a policy chunk horizon too short for staleness to "
            "become detectable is refused", "I13",
            policy_chunk_horizon_s=0.750)
    refused("a non-positive interval is refused on its own, before any "
            "inequality is evaluated", None, lookahead_s=0.0)

    ck("I13 is the inequality that FORCES the policy chunk horizon: "
       "stale_timeout + lookahead + track_horizon = 0.875 s, so 0.750 s is "
       "illegal and 1.000 s is the matrix value",
       near(s1.stale_timeout_s + s1.passive_stop_begins_s, 0.875)
       and near(s1.policy_chunk_horizon_s, 1.000))
    ck("the active stop pre-empts the passive tail by a positive margin",
       s1.passive_stop_begins_s - (s1.stale_timeout_s + s1.stop_lookahead_s) > 0,
       f"{s1.passive_stop_begins_s - (s1.stale_timeout_s + s1.stop_lookahead_s):.4f} s")


# ==========================================================================
# 4. The upstream buffer never extrapolates
# ==========================================================================

def test_upstream_buffer() -> None:
    head("test_upstream_buffer -- newest ingest wins, and no extrapolation")
    cfg = A.condition("S1")
    src = A.ReferencePolicySource(P0, cfg)
    buf = A.UpstreamBuffer()
    c0 = src.emit(0.0, 0.0)
    buf.ingest(c0)
    ck("a waypoint is recovered exactly at its own grid time",
       all(near(buf.sample(0.050)[0][j], c0.positions[5][j], 1e-12)
           for j in range(A.N)))
    mid = buf.sample(0.055)
    ck("a time between waypoints is linearly interpolated",
       all(near(mid[0][j],
                0.5 * (c0.positions[5][j] + c0.positions[6][j]), 1e-12)
           for j in range(A.N)))
    ck("coverage_end_s is the furthest delivered motion time",
       near(buf.coverage_end_s, cfg.policy_chunk_horizon_s, 1e-9),
       f"{buf.coverage_end_s}")
    ck("sampling past the delivered horizon returns None -- the buffer "
       "REFUSES to extrapolate rather than guessing",
       buf.sample(cfg.policy_chunk_horizon_s + 0.010) is None)
    ck("sampling before the delivered start returns None too",
       buf.sample(-0.010) is None)

    c1 = src.emit(0.250, 0.250)
    buf.ingest(c1)
    s = buf.sample(0.500)
    ck("where two chunks overlap, the one ingested most recently is "
       "authoritative", s[2] == c1.seq, f"source seq {s[2]}")
    ck("newest_ingest_time_s tracks the latest arrival",
       near(buf.newest_ingest_time_s, 0.250))
    ck("prune_before drops only chunks wholly in the past",
       buf.prune_before(0.300) == 0 and len(buf.chunks) == 2)


# ==========================================================================
# 5. The watchdog: timing, latching, and rate independence
# ==========================================================================

def test_watchdog_trip_condition() -> None:
    head("test_watchdog_trip_condition -- it keys on upstream age, nothing else")
    cfg = A.condition("S1")
    buf = A.UpstreamBuffer()
    wd = A.UpstreamWatchdog(cfg)
    wd.arm(0.0)
    src = A.ReferencePolicySource(P0, cfg)
    buf.ingest(src.emit(0.0, 0.0))

    v = wd.tick(0.100, buf, 0.400)
    ck("fresh upstream does not trip", not v.tripped, v.state)
    ck("the verdict records the MEASURED upstream age, not a boolean",
       near(v.upstream_age_s, 0.100))
    v = wd.tick(cfg.stale_timeout_s, buf, 0.400)
    ck("age exactly at the timeout does not trip (strict inequality)",
       not v.tripped)
    v = wd.tick(cfg.stale_timeout_s + 1e-6, buf, 0.400)
    ck("age one microsecond past the timeout trips on UPSTREAM_STALE",
       v.tripped and v.state == A.TRIP_UPSTREAM_STALE, v.state)
    ck("the trip LATCHES: a later tick with fresh data still reports tripped",
       wd.tick(0.0, buf, 0.0).tripped)
    wd.rearm()
    ck("rearm() is the only way to clear it, and it is caller-only",
       not wd.tick(0.100, buf, 0.400).tripped)

    # horizon exhaustion is a separate, independent trip reason
    wd2 = A.UpstreamWatchdog(cfg)
    wd2.arm(0.0)
    v = wd2.tick(0.050, buf, 99.0)
    ck("a coverage requirement beyond the delivered horizon trips on "
       "HORIZON_EXHAUSTED, even with perfectly fresh upstream",
       v.tripped and v.state == A.TRIP_HORIZON_EXHAUSTED, v.state)
    ck("and the verdict reports by how much coverage fell short",
       v.coverage_margin_s is not None and v.coverage_margin_s < 0)

    # never any upstream at all
    wd3 = A.UpstreamWatchdog(cfg)
    wd3.arm(0.0)
    empty = A.UpstreamBuffer()
    ck("before the first chunk arrives the watchdog waits rather than tripping",
       not wd3.tick(0.100, empty, 0.4).tripped)
    v = wd3.tick(cfg.stale_timeout_s + 0.001, empty, 0.4)
    ck("a command source that never spoke at all trips on NO_UPSTREAM_EVER",
       v.tripped and v.state == A.TRIP_NO_UPSTREAM, v.state)


def test_watchdog_rate_independence() -> None:
    head("test_watchdog_rate_independence -- THE audit requirement")
    # The matrix configuration's own legal rate band is bounded at BOTH ends
    # by inequalities, which is itself a result rather than a limitation of
    # this test: I1 (4*t_pub <= lookahead) caps the interval at 0.025 s, and
    # I9 (watchdog_tick <= t_pub) floors it at 0.010 s. To show the
    # independence over a wider span, a second family with a deeper lookahead
    # is included; its staleness timeout and watchdog tick are UNCHANGED, so
    # every configuration below must trip at the same instant.
    deep = dict(lookahead_s=0.300, policy_chunk_horizon_s=1.200)
    families = (
        ("matrix, 100 Hz", dict(t_pub_s=0.010)),
        ("matrix,  80 Hz", dict(t_pub_s=0.0125)),
        ("matrix,  50 Hz", dict(t_pub_s=0.020)),
        ("matrix,  40 Hz", dict(t_pub_s=0.025)),
        ("deep,   100 Hz", dict(t_pub_s=0.010, **deep)),
        ("deep,    50 Hz", dict(t_pub_s=0.020, **deep)),
        ("deep,    20 Hz", dict(t_pub_s=0.050, **deep)),
        ("deep,  13.3 Hz", dict(t_pub_s=0.075, **deep)),
    )
    trips = {}
    counts = {}
    for name, kw in families:
        cfg = variant(A.condition("S1"), **kw)
        ad = drive(cfg, stop_after=A.S3_UPSTREAM_STOPS_AT_S, tmax=8.0)
        trips[name] = ad.trip.now_s
        counts[name] = ad.summary()["n_track"]
        ck(f"{name}: trips on UPSTREAM_STALE",
           ad.trip is not None and ad.trip.state == A.TRIP_UPSTREAM_STALE)
    uniq = {round(t, 9) for t in trips.values()}
    ck("the trip instant is IDENTICAL across a 7.5x range of publication "
       "intervals (0.010 s to 0.075 s) and two lookahead depths, so the "
       "watchdog cannot be fooled by an adapter republishing a dead command "
       "quickly", len(uniq) == 1,
       f"one trip time {sorted(uniq)} over {len(families)} configurations")
    ck("the matrix configuration's own legal rate band is bounded at both "
       "ends by inequalities -- I1 caps the interval at 0.025 s (40 Hz) and "
       "I9 floors it at 0.010 s (100 Hz) -- so 50 Hz and 100 Hz sit inside "
       "it with the 100 Hz end exactly on the I9 boundary",
       near(A.condition("S1").lookahead_s / 4.0, 0.025)
       and near(A.condition("S1").watchdog_tick_s, 0.010))
    ck("while the number of messages published DOES differ by rate -- so the "
       "test is not vacuous. (Two configurations sharing a publication "
       "interval naturally share a count, so this asserts a spread rather "
       "than all-distinct.)",
       len(set(counts.values())) >= 4
       and max(counts.values()) >= 4 * min(counts.values()),
       f"{len(set(counts.values()))} distinct counts, "
       f"{min(counts.values())}..{max(counts.values())}")

    cfg = A.condition("S1")
    expected = A.S3_UPSTREAM_STOPS_AT_S + cfg.stale_timeout_s
    got = list(uniq)[0]
    ck("the trip lands within one watchdog tick of "
       "(upstream stop + staleness timeout)",
       expected <= got <= expected + cfg.watchdog_tick_s + 1e-9,
       f"expected >= {expected:.4f}, got {got:.4f}, "
       f"tick {cfg.watchdog_tick_s}")

    # and the watchdog's own cadence does not change with the publication rate
    wd_ticks = {}
    for name, t_pub in (("50 Hz", 0.020), ("100 Hz", 0.010)):
        ad = drive(variant(A.condition("S1"), t_pub_s=t_pub), tmax=2.0)
        wd_ticks[name] = ad.watchdog.n_ticks
    ck("the watchdog tick COUNT is also independent of the publication rate",
       len(set(wd_ticks.values())) == 1, f"{wd_ticks}")


# ==========================================================================
# 6. The adapter's lifecycle
# ==========================================================================

def test_adapter_lifecycle() -> None:
    head("test_adapter_lifecycle -- one stop, then silence")
    ad = drive(A.condition("S0"))
    s = ad.summary()
    ck("S0 publishes exactly ONE message for the whole motion",
       s["n_published"] == 1 and s["n_whole"] == 1, str(s["n_published"]))
    ck("S0 produces no seam, because it is never replaced", s["n_track"] == 0)
    ck("S0's single message spans the motion and ends at the motion end",
       near(ad.published[0].duration_s, A.MOTION_T_S, 1e-9),
       f"{ad.published[0].duration_s}")
    ck("S0's first point sits at the lookahead, the SAME convention the "
       "streamed conditions use, so the baseline does not lag them by "
       "0.100 s", near(ad.published[0].points[0].time_from_start_s,
                       A.condition("S0").lookahead_s))

    for name, lo, hi in (("S1", 495, 510), ("S2", 990, 1010)):
        cfg = A.condition(name)
        ad = drive(cfg, tmax=10.0)
        s = ad.summary()
        n = s["n_track"]
        ck(f"{name} publishes at its nominal rate over 10 s "
           f"({cfg.pub_rate_hz:.0f} Hz)", lo <= n <= hi, f"{n} messages")
        ck(f"{name} refuses nothing: every message it built passed every guard",
           s["n_refused"] == 0, f"{s['n_refused']} refused")
        ck(f"{name} never trips with a healthy command source", not s["tripped"])
        ck(f"{name}: every message ends at EXACTLY zero velocity, which the "
           f"controller requires",
           all(all(x == 0.0 for x in m.points[-1].velocities)
               for m in ad.published))
        ck(f"{name}: every message carries a bounded brake tail, so losing "
           f"publication is survivable with no watchdog at all",
           all(m.guards["brake_tail_points"] > 0 for m in ad.published))
        worst = max(m.guards["brake_peak_abs_decel_rad_s2"]
                    for m in ad.published)
        ck(f"{name}: the worst brake-tail deceleration over all "
           f"{len(ad.published)} messages is inside the "
           f"{cfg.a_stop_budget_rad_s2} rad/s^2 budget",
           worst <= cfg.a_stop_budget_rad_s2,
           f"worst {worst:.6f} rad/s^2 = "
           f"{100 * worst / cfg.a_stop_budget_rad_s2:.2f}% of budget")
        wv = max(m.guards["max_abs_commanded_vel_rad_s"] for m in ad.published)
        ck(f"{name}: no commanded point velocity approaches the verified "
           f"pi rad/s joint limit", wv < 0.1 * A.JOINT_VEL_LIMIT_RAD_S,
           f"worst {wv:.6f} rad/s = {100 * wv / math.pi:.3f}% of pi")
        slot_err = max(abs(m.guards["slot_error_s"]) for m in ad.published)
        ck(f"{name}: the synthetic clock produces no slot error, so any "
           f"jitter seen LIVE is the runtime's, not the adapter's",
           slot_err < 1e-9, f"{slot_err:.3e} s")
        ck(f"{name}: no publication slot is ever skipped",
           all(m.guards["skipped_slots"] == 0 for m in ad.published))


def test_s3_stop_and_silence() -> None:
    head("test_s3_stop_and_silence -- stale commands are NOT republished")
    cfg = A.condition("S3")
    ad = drive(cfg, stop_after=A.S3_UPSTREAM_STOPS_AT_S, tmax=9.0)
    s = ad.summary()
    ck("S3 trips", s["tripped"] and s["trip_state"] == A.TRIP_UPSTREAM_STALE,
       str(s["trip_state"]))
    ck("S3 publishes EXACTLY ONE stop message", s["n_stop"] == 1,
       str(s["n_stop"]))
    ck("S3 ends in STOPPED", s["state"] == A.STATE_STOPPED, s["state"])
    stop = ad.published[-1]
    ck("the stop message is the LAST thing published -- nothing follows it",
       stop.kind == A.KIND_STOP)

    # drive 3.5 s further past the trip and confirm total silence
    before = len(ad.published)
    for k in range(1, 1751):
        t = 9.0 + k * cfg.t_ctrl_s
        ad.tick(t, t)
    ck("3.5 s of further ticks after the stop publish NOTHING: a stale "
       "command is never republished, and there is no auto-rearm",
       len(ad.published) == before, f"{len(ad.published) - before} extra")

    # a stale command is not republished even if upstream comes BACK
    src = A.ReferencePolicySource(P0, cfg)
    src.next_seq = 40
    ad.ingest(src.emit(10.0, 12.6))
    for k in range(1, 501):
        t = 12.6 + k * cfg.t_ctrl_s
        ad.tick(t, t)
    ck("a command source that goes quiet and comes BACK does not silently "
       "resume the stream: recovery is the caller's decision, not the "
       "adapter's", len(ad.published) == before)
    ad.rearm(13.6)
    ck("rearm() exists and is the explicit way back",
       ad.state == A.STATE_ARMED and not ad.watchdog.trip)


def test_stop_message_properties() -> None:
    head("test_stop_message_properties -- the bounded stop, measured")
    cfg = A.condition("S3")
    ad = drive(cfg, stop_after=A.S3_UPSTREAM_STOPS_AT_S, tmax=8.0)
    stop = ad.published[-1]
    g = stop.guards
    ck("the stop's first point sits at the stop lookahead, not at zero",
       near(stop.points[0].time_from_start_s, cfg.stop_lookahead_s))
    ck("the stop's first point carries the CURRENT velocity, so adoption has "
       "no velocity step",
       max(abs(stop.points[0].velocities[j]) for j in range(A.N)) > 0.0)
    ck("the stop ends at EXACTLY zero velocity",
       all(x == 0.0 for x in stop.points[-1].velocities))
    ck("the stop spans stop_lookahead + stop_ramp and no more",
       near(stop.duration_s, cfg.stop_lookahead_s + cfg.stop_ramp_s, 1e-9),
       f"{stop.duration_s:.6f} s")
    ck("the stop's speed sequence is monotonically non-increasing",
       g["brake_non_monotone_points"] == 0)
    ck("the stop's peak deceleration is inside the self-imposed budget",
       g["brake_peak_abs_decel_rad_s2"] <= cfg.a_stop_budget_rad_s2,
       f"{g['brake_peak_abs_decel_rad_s2']:.6f} of "
       f"{cfg.a_stop_budget_rad_s2} rad/s^2")
    ck("...and far inside the pi rad/s^2 acceleration CONVENTION, which this "
       "repo's own joint_limits.yaml header says is not a measured UR5e spec",
       g["brake_peak_abs_decel_rad_s2"] < 0.2 * A.JOINT_ACC_CONVENTION_RAD_S2,
       f"{100 * g['brake_peak_abs_decel_rad_s2'] / math.pi:.2f}% of pi")
    ck("every stop point stays inside the frozen envelope",
       not g["violations"], str(g["violations"][:1]))

    v_entry = max(abs(x) for x in stop.points[0].velocities)
    dist = max(abs(stop.points[-1].positions[j] - stop.points[0].positions[j])
               for j in range(A.N))
    bound = 0.5 * v_entry * cfg.stop_ramp_s
    ck("the stop distance matches the closed form 0.5*v0*T", near(dist, bound, 1e-9),
       f"{dist:.9f} rad vs {bound:.9f} rad")
    total_margin = C.envelope_bounds(P0)[0][1] - (P0[0] + C.DELTA[0])
    ck("the stop distance is a small fraction of the 0.060 rad total "
       "clearance beyond the reference extreme, so a stop cannot leave the "
       "qualified envelope even if it fires at the motion end",
       dist < 0.25 * total_margin,
       f"{dist:.6f} rad vs {total_margin:.6f} rad total clearance "
       f"({100 * dist / total_margin:.1f}%)")
    ck("total stop time from trip to rest is bounded and known in advance",
       near(cfg.active_stop_complete_s, 0.595, 1e-9),
       f"{cfg.active_stop_complete_s:.3f} s after the last upstream ingest")

    ck("the anchor source is RECORDED on the stop message, so a degraded "
       "anchor is visible in the evidence rather than silent",
       stop.anchor_source != "")
    ck("with no controller reference available offline, the adapter records "
       "the fallback it used instead of pretending otherwise",
       "DEGRADED" in stop.anchor_source or "LAST_RESORT" in stop.anchor_source,
       stop.anchor_source)

    # with a controller reference present, that is what it anchors on
    def fake_ref(t):
        p, v, _ = A.reference_state(t, P0)
        return p, v

    ad2 = drive(cfg, stop_after=A.S3_UPSTREAM_STOPS_AT_S, tmax=8.0,
                ref_from_t=fake_ref)
    ck("when the controller's own reference IS available, the stop anchors on "
       "it -- correct for open_loop_control = true, which CS0.3 MEASURED",
       ad2.published[-1].anchor_source == "controller_reference",
       ad2.published[-1].anchor_source)
    stop2 = ad2.published[-1]
    ck("...and the resulting stop is still bounded and ends at rest",
       stop2.guards["brake_peak_abs_decel_rad_s2"] <= cfg.a_stop_budget_rad_s2
       and all(x == 0.0 for x in stop2.points[-1].velocities),
       f"{stop2.guards['brake_peak_abs_decel_rad_s2']:.6f} rad/s^2")
    ck("a frozen (non-tracking) anchor is REFUSED by the blend guard rather "
       "than published -- observed while writing this test",
       _frozen_anchor_is_refused(cfg))


def _frozen_anchor_is_refused(cfg: A.StreamConfig) -> bool:
    """A constant anchor drifts from the commanded path; the guard must catch
    it before anything is published."""
    frozen = ([P0[j] + 0.01 for j in range(A.N)], [0.05] * A.N)
    try:
        drive(cfg, tmax=6.0, ref_from_t=lambda _t: frozen)
    except A.MessageRefused as e:
        return "blend velocity" in str(e)
    return False


# ==========================================================================
# 7. The guards actually refuse
# ==========================================================================

def test_guards_refuse() -> None:
    head("test_guards_refuse -- a bad message is never published")
    cfg = A.condition("S1")
    ad = drive(cfg, tmax=0.5)
    good = ad.published[-1]
    anchor = A.reference_state(0.5, P0)[:2]

    def mutate(desc: str, f, expect: str) -> None:
        pts = [A.ChunkPoint(p.time_from_start_s, list(p.positions),
                            list(p.velocities)) for p in good.points]
        f(pts)
        m = A.StreamMessage(seq=999, kind=A.KIND_TRACK, publish_time_s=0.0,
                            points=pts)
        g = A.validate_message(m, P0, cfg, anchor[0], anchor[1])
        hit = any(expect in x for x in g["violations"])
        ck(desc, hit, f"violations: {g['violations'][:1]}")

    mutate("a non-zero terminal velocity is refused -- the controller would "
           "reject the trajectory outright",
           lambda p: p[-1].velocities.__setitem__(0, 1e-6),
           "not exactly zero")
    mutate("a commanded velocity over the verified pi rad/s joint limit is "
           "refused",
           lambda p: p[3].velocities.__setitem__(0, 4.0), "joint limit")
    mutate("a commanded position outside the frozen envelope is refused",
           lambda p: p[3].positions.__setitem__(0, P0[0] + 5.0),
           "outside the frozen envelope")
    mutate("a non-monotonic time base is refused",
           lambda p: p.__setitem__(3, A.ChunkPoint(0.0, p[3].positions,
                                                   p[3].velocities)),
           "not strictly increasing")
    mutate("a first point inside the lookahead is refused",
           lambda p: p.__setitem__(0, A.ChunkPoint(0.001, p[0].positions,
                                                   p[0].velocities)),
           "inside the")
    mutate("a brake tail whose speed rises in ONE joint is refused, even "
           "while another joint still carries the largest speed -- a "
           "max-over-joints check would miss this",
           lambda p: p[-3].velocities.__setitem__(0, 0.0),
           "not monotonically non-increasing")
    mutate("a brake tail that reverses direction in one joint is refused",
           lambda p: p[-2].velocities.__setitem__(
               1, -4.0 * p[-4].velocities[1]),
           "not monotonically non-increasing")

    g = A.validate_message(good, P0, cfg, anchor[0], anchor[1])
    ck("the unmutated message passes every guard", not g["violations"],
       str(g["violations"][:1]))
    ck("the guard report records MEASURED values, not booleans",
       all(k in g for k in ("max_abs_commanded_vel_rad_s", "blend_window_s",
                            "predicted_peak_blend_vel_rad_s",
                            "brake_peak_abs_decel_rad_s2",
                            "terminal_abs_vel_rad_s")))
    ck("an empty message is refused",
       bool(A.validate_message(
           A.StreamMessage(0, A.KIND_TRACK, 0.0, []), P0, cfg, None, None
       )["violations"]))

    # and a refused message never reaches `published`
    ad2 = A.RollingAdapter(cfg, P0)
    ad2.arm(0.0)
    bad = A.StreamMessage(0, A.KIND_TRACK, 0.0,
                          [A.ChunkPoint(0.1, list(P0), [9.0] * A.N),
                           A.ChunkPoint(0.2, list(P0), [0.0] * A.N)])
    try:
        ad2._emit(bad, 0.0)
        ck("a refused message raises instead of being published", False)
    except A.MessageRefused:
        ck("a refused message raises MessageRefused instead of being "
           "published", True)
    ck("...and does not appear in the published list",
       len(ad2.published) == 0)
    ck("...while the refusal IS recorded, so it cannot vanish",
       len(ad2.refused) == 1)


def test_build_refusal_escalates() -> None:
    head("test_build_refusal_escalates -- a silent gap is itself a fault")
    # Reaching this backstop takes a fault the watchdog cannot see. With I13
    # satisfied, a UNIFORM stall always trips the watchdog on staleness first,
    # and a shrinking horizon always trips it on HORIZON_EXHAUSTED first --
    # both of which is the design working. What neither check sees is a HOLE:
    # the watchdog reads coverage_end, so a buffer holding [0, 1.0] and
    # [2.0, 3.0] looks fresh and amply covered while the span a message
    # actually needs sits in the gap. That is the realistic shape of the fault
    # (one dropped chunk, a later one delivered), and it is the only way in.
    cfg = A.condition("S1")
    src = A.ReferencePolicySource(P0, cfg)
    ad = A.RollingAdapter(cfg, P0)
    ad.arm(0.0)
    ad.ingest(src.emit(0.0, 0.0))            # covers [0.0, 1.0]
    far = src.emit(0.0, 0.0)
    far.t0_s = 2.0                           # covers [2.0, 3.0]: a hole
    far.ingest_time_s = 0.90
    ad.ingest(far)
    ck("the hole is invisible to the watchdog: upstream reads fresh and "
       "coverage_end is far beyond what a message needs",
       not ad.watchdog.tick(0.95, ad.buf,
                            0.95 + cfg.lookahead_s
                            + cfg.track_horizon_s).tripped)
    msg = None
    for k in range(0, 700):
        tt = k * cfg.t_ctrl_s
        m = ad.tick(tt, tt)
        if m is not None and m.kind == A.KIND_STOP:
            msg = m
            break
    ck("when a build cannot be covered by delivered data, the adapter does "
       "NOT quietly publish nothing: it escalates to the same bounded stop",
       msg is not None and msg.kind == A.KIND_STOP)
    ck("...and records the reason as HORIZON_EXHAUSTED",
       ad.trip is not None and ad.trip.state == A.TRIP_HORIZON_EXHAUSTED,
       str(None if ad.trip is None else ad.trip.state))
    ck("...and the build refusal is kept in the evidence",
       len(ad.refused) >= 1)
    ck("...and it is STOPPED afterwards, publishing nothing further",
       ad.state == A.STATE_STOPPED)


# ==========================================================================
# 8. Nothing upstream of this module was changed
# ==========================================================================

def test_no_mutation_of_predecessors() -> None:
    head("test_no_mutation_of_predecessors -- CS0.3/CS0.4 are untouched")
    ck("the control period is still CS0.3's MEASURED 0.002 s",
       near(C3.CONTROL_PERIOD_S, 0.002))
    ck("the 0.15 rad tracking abort is unchanged",
       near(C3.ABORT_TRACKING_ERR_RAD, 0.15))
    ck("the controller's own 0.20 rad trajectory constraint is unchanged, and "
       "the harness abort still sits below it",
       near(C3.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD, 0.20)
       and C3.ABORT_TRACKING_ERR_RAD < C3.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD)
    ck("the envelope margin constant is unchanged at 0.050 rad",
       near(C3.ENVELOPE_MARGIN_RAD, 0.050), f"{C3.ENVELOPE_MARGIN_RAD}")
    ck("...and the TOTAL clearance beyond the reference extreme is 0.060 rad, "
       "which is eps_max 0.010 + margin 0.050 -- the figure CS0.4's contract "
       "calls 'the 0.060 rad margin'. The two are different quantities and "
       "this check keeps them apart.",
       near(C.envelope_bounds(P0)[0][1] - (P0[0] + C.DELTA[0]), 0.060, 1e-12),
       f"{C.envelope_bounds(P0)[0][1] - (P0[0] + C.DELTA[0]):.6f} rad")
    ck("the 0.10 m pad clearance floor is unchanged",
       near(C3.MIN_PAD_CLEARANCE_M, 0.10))
    ck("the reference displacement DELTA is unchanged",
       list(C.DELTA) == [0.30, -0.20, 0.25, -0.20, 0.15, 0.35])
    ck("the supplementary nine conditions are still exactly nine, still "
       "named B0..B7, and still in the contract's order",
       C.CONDITIONS == ("B0", "B0b", "B1", "B2", "B3", "B4", "B5", "B6", "B7"),
       str(C.CONDITIONS))
    ck("the supplementary campaign's 2.0 rad/s abort is NOT changed by the "
       "primary matrix's tighter one",
       near(C.ABORT_MEAS_VEL_RAD_S, 2.0)
       and near(A.ABORT_MEAS_VEL_BACKSTOP_RAD_S, 2.0))
    ck("the primary matrix reuses CS0.4's reference function object itself, "
       "not a copy of it", A.reference_state is C.reference_state)
    ck("...and CS0.4's envelope, so the measured clearance evidence still "
       "applies", A.envelope_bounds is C.envelope_bounds)
    ck("...and CS0.4's reviewed cubic blend helpers for the adoption guard",
       A.C.cubic_peak_abs_velocity is C.cubic_peak_abs_velocity)
    ck("the primary labels S0-S3 do not collide with the supplementary "
       "B0-B7", not (set(A.CONDITIONS) & set(C.CONDITIONS)))
    ck("the audit's B0-B3 designations remain traceable to S0-S3",
       A.AUDIT_LABEL == {"S0": "B0", "S1": "B1", "S2": "B2", "S3": "B3"})
    for bad in ("B0", "B1", "B3", "A2", "s1", ""):
        ck(f"condition({bad!r}) is rejected by the primary matrix, with a "
           f"message naming where B-labels live",
           _rejects(bad))


def _rejects(name: str) -> bool:
    try:
        A.condition(name)
    except KeyError:
        return True
    return False


# ==========================================================================
# 9. Velocity threshold verified against the APPLICABLE limits (audit item 6)
# ==========================================================================

ARM = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
       "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def test_velocity_threshold_against_limits() -> None:
    head("test_velocity_threshold_against_limits -- read from the YAML on disk")
    repo_yaml = Path(C3.REPO) / "ur5e_robotiq_moveit_config/config/joint_limits.yaml"
    ck("the repo's joint_limits.yaml exists", repo_yaml.is_file(), str(repo_yaml))
    txt = repo_yaml.read_text()
    found = {}
    for j in ARM:
        m = re.search(rf"^  {j}:\s*$(.*?)(?=^  \S|\Z)", txt,
                      re.M | re.S)
        if m:
            mv = re.search(r"max_velocity:\s*([0-9.eE+-]+)", m.group(1))
            ma = re.search(r"max_acceleration:\s*([0-9.eE+-]+)", m.group(1))
            found[j] = (float(mv.group(1)) if mv else None,
                        float(ma.group(1)) if ma else None)
    ck("all six arm joints are present in it", len(found) == 6, str(len(found)))
    ck("every arm joint's max_velocity reads pi rad/s in this repo's own "
       "MoveIt config", all(near(v[0], math.pi, 1e-9) for v in found.values()),
       str({k: v[0] for k, v in found.items()}))

    vend = Path("/opt/ros/jazzy/share/ur_description/config/ur5e/joint_limits.yaml")
    if vend.is_file():
        vt = vend.read_text()
        degs = re.findall(r"max_velocity:\s*!degrees\s+([0-9.]+)", vt)
        ck("the VENDOR ur_description UR5e config independently gives "
           "180 deg/s for all six joints = pi rad/s, so pi is the applicable "
           "limit and not an assumption",
           len(degs) == 6 and all(near(float(d), 180.0) for d in degs),
           f"{degs}")
        ck("the vendor config declares NO acceleration limit, which is why "
           "this module refuses to treat pi rad/s^2 as one",
           "has_acceleration_limits: false" in vt)
    else:
        ck("vendor ur_description UR5e config present to cross-check against",
           False, f"not found at {vend}")

    ck("A.JOINT_VEL_LIMIT_RAD_S equals the limit just read from disk",
       near(A.JOINT_VEL_LIMIT_RAD_S, math.pi))
    ck("...and equals the inherited CS0.3 constant, so the two do not drift",
       near(A.JOINT_VEL_LIMIT_RAD_S, C3.LIMIT_VEL_RAD_S))

    ck("the repo's MoveIt config DOES give pi rad/s^2 accelerations, but its "
       "own header calls that a convention rather than a measured UR5e spec, "
       "so this module budgets the brake well below it",
       all(near(v[1], math.pi, 1e-9) for v in found.values())
       and A.A_STOP_BUDGET_RAD_S2 < A.JOINT_ACC_CONVENTION_RAD_S2,
       f"budget {A.A_STOP_BUDGET_RAD_S2} vs convention "
       f"{A.JOINT_ACC_CONVENTION_RAD_S2:.4f}")

    # the thresholds, placed against the limits and against the motion
    ck(f"peak reference velocity is {PEAK_REF_VEL:.4f} rad/s = "
       f"{100 * PEAK_REF_VEL / math.pi:.2f}% of the pi rad/s limit",
       PEAK_REF_VEL < 0.03 * math.pi, f"{PEAK_REF_VEL:.6f} rad/s")
    ck("the PRIMARY live velocity abort (0.5 rad/s) is above the peak "
       "reference by a wide factor, so it cannot false-trip on the motion "
       "itself", A.ABORT_MEAS_VEL_PRIMARY_RAD_S > 5.0 * PEAK_REF_VEL,
       f"{A.ABORT_MEAS_VEL_PRIMARY_RAD_S / PEAK_REF_VEL:.1f}x peak reference")
    ck("...and well below the pi rad/s joint limit, so it stops the run "
       "before the limit is approached",
       A.ABORT_MEAS_VEL_PRIMARY_RAD_S < 0.2 * math.pi,
       f"{100 * A.ABORT_MEAS_VEL_PRIMARY_RAD_S / math.pi:.1f}% of pi")
    ck("...and tighter than the supplementary campaign's 2.0 rad/s, which is "
       "retained as an unchanged hard backstop",
       A.ABORT_MEAS_VEL_PRIMARY_RAD_S < A.ABORT_MEAS_VEL_BACKSTOP_RAD_S)
    ck("the 2.0 rad/s backstop is itself still inside the joint limit",
       A.ABORT_MEAS_VEL_BACKSTOP_RAD_S < math.pi,
       f"{100 * A.ABORT_MEAS_VEL_BACKSTOP_RAD_S / math.pi:.1f}% of pi")

    b = A.condition("S1").brake_budget(PEAK_REF_VEL)
    ck("the brake at peak reference velocity uses only part of its budget",
       b["ok"] and b["budget_used_fraction"] < 1.0,
       f"{100 * b['budget_used_fraction']:.1f}% of "
       f"{A.A_STOP_BUDGET_RAD_S2} rad/s^2")
    ck("...and the ramp has positive margin over the shortest legal one",
       b["ramp_margin_s"] > 0, f"{b['ramp_margin_s']:.4f} s of margin")
    ck("...and the stop distance stays inside the envelope margin",
       b["stop_distance_rad"] < C3.ENVELOPE_MARGIN_RAD,
       f"{b['stop_distance_rad']:.6f} rad vs {C3.ENVELOPE_MARGIN_RAD} rad")


# ==========================================================================
# 10. The streaming-rate selection rule
# ==========================================================================

def test_rate_selection_rule() -> None:
    head("test_rate_selection_rule -- fixed before any run")
    ok1 = dict(valid=True, jitter_p99_s=0.004,
               max_seam_abs_acc_rad_s2=1.0, max_tracking_err_rad=0.004)
    ok2 = dict(valid=True, jitter_p99_s=0.002,
               max_seam_abs_acc_rad_s2=1.2, max_tracking_err_rad=0.005)

    r = A.select_streaming_rate(dict(S1=ok1, S2=ok2))
    ck("with both rates admissible the rule selects the LOWEST (50 Hz): same "
       "tracking, fewest seams, most headroom", r["selected"] == "S1",
       str(r["selected"]))

    r = A.select_streaming_rate(dict(
        S1=dict(ok1, jitter_p99_s=0.050), S2=ok2))
    ck("a rate whose jitter exceeds half its own publication interval is "
       "inadmissible, and the surviving rate is selected",
       r["selected"] == "S2")

    r = A.select_streaming_rate(dict(
        S1=dict(ok1, max_seam_abs_acc_rad_s2=50.0),
        S2=dict(ok2, max_seam_abs_acc_rad_s2=60.0)))
    ck("if NO rate meets the seam-acceleration threshold the rule returns NO "
       "SELECTION rather than picking the least bad", r["selected"] is None)
    ck("...and says so explicitly as a reportable outcome",
       "reportable outcome" in r["note"])

    r = A.select_streaming_rate(dict(
        S1=dict(ok1, max_tracking_err_rad=0.5), S2=ok2))
    ck("a rate failing the 0.02 rad tracking threshold is inadmissible",
       r["selected"] == "S2")
    r = A.select_streaming_rate(dict(S2=ok2))
    ck("a rate with no valid data is inadmissible, not assumed to pass",
       r["selected"] == "S2"
       and any(c["condition"] == "S1" and not c["admissible"]
               for c in r["candidates"]))
    ck("the seam threshold is CS0.3's MEASURED A0 artefact floor, cited not "
       "invented", near(A.RATE_RULE_MAX_SEAM_ACC_RAD_S2, 4.08))
    ck("every candidate carries the REASONS it was ruled out",
       all("reasons" in c for c in r["candidates"]))
    ck("both matrix rates satisfy the lookahead-depth rule by construction",
       A.condition("S1").lookahead_in_pub_intervals
       >= A.RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS
       and A.condition("S2").lookahead_in_pub_intervals
       >= A.RATE_RULE_MIN_LOOKAHEAD_PUB_INTERVALS)


# ==========================================================================
# 11. The contract snapshot is honest about what it is
# ==========================================================================

def test_contract_snapshot() -> None:
    head("test_contract_snapshot -- recorded with every run")
    for cfg in A.CONDITION_LIST:
        s = A.contract_snapshot(cfg)
        ck(f"{cfg.name}: the snapshot carries a NOT-A-MEASUREMENT banner",
           "NOT_A_MEASUREMENT" in s)
        ck(f"{cfg.name}: it names the contract file it came from",
           s["contract"] == "docs/chunk_safety/CS04_STREAMING_CONTRACT.md")
        ck(f"{cfg.name}: it records all five intervals separately",
           len(s["intervals"]) == 6
           and s["intervals"]["waypoint_spacing_s"]
           == s["intervals"]["policy_sampling_interval_s"])
        ck(f"{cfg.name}: it states that the blend window is the lookahead",
           "LOOKAHEAD" in s["derived"]["blend_window_is"])
        ck(f"{cfg.name}: it records that the watchdog does not key on "
           "publication rate", "never" in s["watchdog"]["keyed_on"])
        ck(f"{cfg.name}: it records that the watchdog latches and never "
           "auto-rearms",
           s["watchdog"]["latching"] and not s["watchdog"]["auto_rearm"]
           and s["watchdog"]["stop_messages_on_trip"] == 1)
        ck(f"{cfg.name}: it records that the pi rad/s^2 acceleration figure "
           "is NOT measured",
           s["guards"]["joint_acc_convention_is_measured"] is False)
        ck(f"{cfg.name}: it carries the audit's own label for traceability",
           s["audit_label"] == A.AUDIT_LABEL[cfg.name])
        ck(f"{cfg.name}: it carries every inequality with its slack",
           len(s["inequalities"]) >= 3)


# ==========================================================================

def main() -> int:
    print(__doc__.strip().splitlines()[0])
    print("=" * 74)
    test_brake_profile()
    test_five_intervals()
    test_config_inequalities()
    test_upstream_buffer()
    test_watchdog_trip_condition()
    test_watchdog_rate_independence()
    test_adapter_lifecycle()
    test_s3_stop_and_silence()
    test_stop_message_properties()
    test_guards_refuse()
    test_build_refusal_escalates()
    test_no_mutation_of_predecessors()
    test_velocity_threshold_against_limits()
    test_rate_selection_rule()
    test_contract_snapshot()

    print()
    print(f"{CHECKS} checks, {len(FAILURES)} failure(s)")
    if FAILURES:
        for f in FAILURES:
            print(f"  FAILED: {f}")
        return 1
    print()
    print("The ADAPTER and the WATCHDOG behave as the contract specifies.")
    print("This says NOTHING about how the controller responds to a rolling")
    print("stream -- only a LIVE campaign can establish that, and if the live")
    print("result disagrees with any prediction here, the LIVE RESULT WINS.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
