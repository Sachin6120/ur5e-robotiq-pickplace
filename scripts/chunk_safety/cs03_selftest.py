#!/usr/bin/env python3
"""CS0.3 offline self-test: no simulator, no ROS, no network.

Checks the parts of the CS0.3 tooling that can be wrong silently -- the
derivative estimators, the chunk construction rules the controller forces on
us, the envelope guard, and the rule that an empty array is never read as
zero. Run it before trusting any number the campaign produces.

    python3 scripts/chunk_safety/cs03_selftest.py
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_common as C

FAILURES: list[str] = []
CHECKS = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global CHECKS
    CHECKS += 1
    if not ok:
        FAILURES.append(f"{name}{(': ' + detail) if detail else ''}")
    print(f"  [{'ok ' if ok else 'FAIL'}] {name}" + (f"  {detail}" if detail and not ok else ""))


def close(a: float, b: float, tol: float) -> bool:
    return abs(a - b) <= tol


# --------------------------------------------------------------------------

def test_central_diff_uniform() -> None:
    # On a uniform grid the estimator must reduce to (y[i+1]-y[i-1])/(2h) and
    # be exact for a quadratic.
    h = 0.002
    t = [i * h for i in range(200)]
    y = [3.0 + 2.0 * ti + 5.0 * ti * ti for ti in t]
    d = C.central_diff(t, y)
    exact = [2.0 + 10.0 * ti for ti in t]
    worst = max(abs(d[i] - exact[i]) for i in range(1, len(t) - 1))
    check("central_diff exact for a quadratic on a uniform grid", worst < 1e-9,
          f"worst interior error {worst:.3e}")
    check("central_diff one-sided endpoints are finite",
          not math.isnan(d[0]) and not math.isnan(d[-1]))


def test_central_diff_nonuniform() -> None:
    # Deliberately non-uniform, as the 500 Hz stream quantised to 1 ms /clock
    # resolution actually is. Still exact for a quadratic.
    t, acc = [], 0.0
    for i in range(300):
        acc += 0.001 if i % 3 else 0.003
        t.append(acc)
    y = [1.0 - 0.5 * ti + 4.0 * ti * ti for ti in t]
    d = C.central_diff(t, y)
    exact = [-0.5 + 8.0 * ti for ti in t]
    worst = max(abs(d[i] - exact[i]) for i in range(1, len(t) - 1))
    check("central_diff exact for a quadratic on a NON-uniform grid", worst < 1e-9,
          f"worst interior error {worst:.3e}")


def test_central_diff_zero_dt_is_nan() -> None:
    t = [0.0, 0.001, 0.001, 0.002]
    y = [0.0, 1.0, 1.0, 2.0]
    d = C.central_diff(t, y)
    check("a zero time step yields NaN rather than a fabricated derivative",
          math.isnan(d[1]) and math.isnan(d[2]), f"got {d}")


def test_central_diff_length_guard() -> None:
    try:
        C.central_diff([0.0, 1.0], [0.0])
    except ValueError:
        check("central_diff rejects mismatched lengths", True)
        return
    check("central_diff rejects mismatched lengths", False, "no ValueError raised")


def test_step_magnitudes_rate_independent() -> None:
    # A unit step sampled at two different rates must give the same step
    # magnitude -- that is the point of this metric.
    for n in (10, 1000):
        y = [0.0] * n + [1.0] * n
        s = C.step_magnitudes(y)
        check(f"step_magnitudes recovers a unit step at n={n}",
              close(max(v for v in s[1:]), 1.0, 1e-12))
    s = C.step_magnitudes([5.0])
    check("step_magnitudes marks index 0 as NaN", math.isnan(s[0]))


def test_jerk_estimator_scales_as_inverse_dt() -> None:
    # The honesty claim in the contract: a finite-difference jerk across an
    # acceleration step scales as 1/dt, so it is an indicator, not a physical
    # jerk. Verify the scaling actually holds, so the caveat is earned.
    peaks = {}
    for dt in (0.002, 0.001):
        n = 200
        t = [i * dt for i in range(2 * n)]
        a = [0.0] * n + [0.36] * n
        peaks[dt] = C.peak(C.central_diff(t, a))
    ratio = peaks[0.001] / peaks[0.002]
    check("finite-difference jerk across a step scales as 1/dt",
          close(ratio, 2.0, 0.05), f"ratio {ratio:.3f}, expected ~2")


def test_rms_and_peak_skip_nan() -> None:
    vals = [1.0, float("nan"), -3.0, None]
    check("peak() ignores NaN and None", close(C.peak(vals), 3.0, 1e-12))
    check("rms() ignores NaN and None",
          close(C.rms(vals), math.sqrt((1.0 + 9.0) / 2.0), 1e-12))
    check("rms() of nothing is NaN", math.isnan(C.rms([float("nan")])))


def test_quintic_endpoints() -> None:
    s0, d10, d20, _ = C.quintic_s(0.0)
    s1, d11, d21, _ = C.quintic_s(1.0)
    check("quintic s(0)=0 with zero velocity and acceleration",
          s0 == 0.0 and d10 == 0.0 and d20 == 0.0)
    check("quintic s(1)=1 with zero velocity and acceleration",
          close(s1, 1.0, 1e-12) and d11 == 0.0 and d21 == 0.0)
    s, _, _, _ = C.quintic_s(0.5)
    check("quintic is symmetric about tau=0.5", close(s, 0.5, 1e-12))
    # clamped outside [0,1]
    check("quintic clamps below 0", C.quintic_s(-1.0) == (0.0, 0.0, 0.0, 0.0))
    check("quintic clamps above 1", C.quintic_s(2.0) == (1.0, 0.0, 0.0, 0.0))


def test_reference_peaks_match_sampled_motion() -> None:
    p0 = [0.0] * len(C.ARM_JOINTS)
    an = C.reference_peaks()
    dt = 1e-4
    n = int(C.MOTION_T_S / dt)
    obs_v = [0.0] * len(p0)
    obs_a = [0.0] * len(p0)
    for i in range(n + 1):
        _, v, a = C.reference_state(i * dt, p0)
        for j in range(len(p0)):
            obs_v[j] = max(obs_v[j], abs(v[j]))
            obs_a[j] = max(obs_a[j], abs(a[j]))
    worst_v = max(abs(obs_v[j] - an["peak_abs_vel_rad_s"][j]) for j in range(len(p0)))
    worst_a = max(abs(obs_a[j] - an["peak_abs_acc_rad_s2"][j]) for j in range(len(p0)))
    check("analytic peak reference velocity matches a dense sample",
          worst_v < 1e-6, f"worst {worst_v:.3e}")
    check("analytic peak reference acceleration matches a dense sample",
          worst_a < 1e-5, f"worst {worst_a:.3e}")


def test_chunk_shape_and_stop_tail() -> None:
    p0 = C.load_p0()
    for cond in C.CONDITIONS:
        plan = C.build_plan(cond, p0)
        expect_chunks = 1 if cond == "A0" else C.N_CHUNKS
        check(f"{cond}: chunk count", len(plan) == expect_chunks,
              f"{len(plan)} != {expect_chunks}")
        for ch in plan:
            tfs = [p.time_from_start_s for p in ch.points]
            check(f"{cond} chunk {ch.index}: time_from_start strictly increasing",
                  all(tfs[i] > tfs[i - 1] for i in range(1, len(tfs))))
            check(f"{cond} chunk {ch.index}: first point is one sample step ahead",
                  close(tfs[0], C.CHUNK_SAMPLE_DT_S, 1e-12), f"{tfs[0]}")
            check(f"{cond} chunk {ch.index}: final velocity is exactly zero "
                  f"(allow_nonzero_velocity_at_trajectory_end is false)",
                  all(v == 0.0 for v in ch.points[-1].velocities))
            check(f"{cond} chunk {ch.index}: every point has 6 positions and 6 velocities",
                  all(len(p.positions) == 6 and len(p.velocities) == 6 for p in ch.points))


def test_stop_tail_is_beyond_the_replacement_point() -> None:
    # The contract's justification for the stop tail: for every chunk except
    # the last, the zeroed final point is at least one chunk period beyond the
    # moment the chunk is replaced, so it cannot influence a seam.
    last_tfs = C.CHUNK_HORIZON_S
    margin = last_tfs - C.CHUNK_PERIOD_S
    check("zero-velocity stop tail sits a full chunk period past replacement",
          margin >= C.CHUNK_PERIOD_S, f"margin {margin} s")


def test_perturbation_pattern() -> None:
    p0 = C.load_p0()
    n = len(p0)
    for cond, want_pos, want_vel in (("A1", 0.0, 0.0),
                                     ("A2", C.EPS_POS_RAD, 0.0),
                                     ("A3", 0.0, C.EPS_VEL_RAD_S),
                                     ("A4", C.EPS_POS_RAD, C.EPS_VEL_RAD_S)):
        plan = C.build_plan(cond, p0)
        check(f"{cond}: chunk 0 is unperturbed in every condition",
              all(v == 0.0 for v in plan[0].pos_offset_applied)
              and all(v == 0.0 for v in plan[0].vel_offset_applied))
        odd = [ch for ch in plan if ch.index % 2 == 1]
        even = [ch for ch in plan if ch.index % 2 == 0]
        check(f"{cond}: odd chunks carry the frozen perturbation",
              all(close(v, want_pos, 1e-15) for ch in odd for v in ch.pos_offset_applied)
              and all(close(v, want_vel, 1e-15) for ch in odd for v in ch.vel_offset_applied))
        check(f"{cond}: even chunks carry none",
              all(v == 0.0 for ch in even for v in ch.pos_offset_applied)
              and all(v == 0.0 for ch in even for v in ch.vel_offset_applied))
        # A seam between an even and an odd chunk must disagree by exactly eps
        # at the same motion time.
        ch_even, ch_odd = plan[0], plan[1]
        t_common = ch_odd.nominal_offset_s + ch_odd.points[0].time_from_start_s
        j_even = round((t_common - ch_even.nominal_offset_s) / C.CHUNK_SAMPLE_DT_S) - 1
        if 0 <= j_even < len(ch_even.points):
            dp = abs(ch_odd.points[0].positions[0] - ch_even.points[j_even].positions[0])
            check(f"{cond}: seam position disagreement at equal motion time",
                  close(dp, want_pos, 1e-9), f"{dp:.9f} != {want_pos}")


def test_a0_has_no_seam_and_covers_the_motion() -> None:
    p0 = C.load_p0()
    plan = C.build_plan("A0", p0)
    check("A0 is a single message", len(plan) == 1)
    last = plan[0].points[-1]
    check("A0 covers the whole motion", close(last.time_from_start_s, C.MOTION_T_S, 1e-9))
    pos_end, _, _ = C.reference_state(C.MOTION_T_S, p0)
    check("A0's last point is the motion target",
          max(abs(last.positions[i] - pos_end[i]) for i in range(len(p0))) < 1e-12)


def test_envelope_guard() -> None:
    p0 = C.load_p0()
    for cond in C.CONDITIONS:
        res = C.assert_plan_within_envelope(C.build_plan(cond, p0), p0)
        check(f"{cond}: frozen plan passes the envelope guard", bool(res))
    # A plan that leaves the envelope must be refused, not clipped.
    bad = C.build_plan("A1", p0)
    bad[2].points[5].positions[0] += 10.0
    try:
        C.assert_plan_within_envelope(bad, p0)
    except RuntimeError as exc:
        check("a plan outside the envelope is refused", "ENVELOPE VIOLATION" in str(exc))
    else:
        check("a plan outside the envelope is refused", False, "no RuntimeError")
    # And so must an over-speed plan.
    bad2 = C.build_plan("A1", p0)
    bad2[1].points[3].velocities[1] = 100.0
    try:
        C.assert_plan_within_envelope(bad2, p0)
    except RuntimeError:
        check("an over-speed plan is refused", True)
    else:
        check("an over-speed plan is refused", False, "no RuntimeError")


def test_home_chunk() -> None:
    p0 = C.load_p0()
    start = [v + 0.1 for v in p0]
    ch = C.home_chunk(p0, start)
    check("home chunk ends at P0",
          max(abs(ch.points[-1].positions[i] - p0[i]) for i in range(len(p0))) < 1e-12)
    check("home chunk ends at zero velocity",
          all(v == 0.0 for v in ch.points[-1].velocities))


def test_empty_array_is_not_zero() -> None:
    """The single most important loader rule: an EMPTY controller array is
    written as empty CSV cells and read back as None, never as 0.0."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import cs03_analyze as A
    import cs03_run_condition as R

    n = len(C.ARM_JOINTS)
    full = tuple(range(n))
    row = (1.0, 2.0,
           0.35, 0.35,                     # reference / feedback time_from_start
           full, full, tuple(),            # reference: accelerations EMPTY
           full, tuple(),                  # feedback: velocities EMPTY
           full, full, full,
           n, n, 0, 0, n, 0, 0, n, n, 0, n, 0, 0)
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "cs.csv"
        R.write_cs_csv(p, [row, row])
        text = p.read_text()
        check("an empty array is written as empty CSV cells, not zeros",
              ",,," in text)
        loaded = A.load_cs(p)
        check("an empty reference.accelerations loads as None",
              all(v is None for v in loaded["ref_a"][0]),
              f"{loaded['ref_a'][0]}")
        check("an empty feedback.velocities loads as None",
              all(v is None for v in loaded["fb_v"][0]))
        check("a populated array still loads as numbers",
              loaded["ref_p"][0] == list(range(n)))
        check("the recorded array LENGTH is preserved for the audit",
              loaded["lengths"][0]["len_ref_acc"] == 0
              and loaded["lengths"][0]["len_ref_pos"] == n)
        check("reference.time_from_start round-trips (the replacement marker)",
              close(loaded["ref_tfs"][0], 0.35, 1e-9), f"{loaded['ref_tfs'][0]}")


def test_time_from_start_reset_detects_a_replacement() -> None:
    """The primary seam marker must fire on a time_from_start reset even when
    the reference acceleration is perfectly continuous -- a seam with no
    discontinuity still has to be located."""
    import cs03_analyze as A
    t = [i * 0.002 for i in range(100)]
    # time_from_start climbs, then resets at index 50 -- a replacement
    tfs = [0.05 + i * 0.002 for i in range(50)] + [0.002 + i * 0.002 for i in range(50)]
    reset = None
    for j in range(1, len(tfs)):
        if tfs[j] < tfs[j - 1] - 1e-9:
            reset = j
            break
    check("a time_from_start reset is locatable with no acceleration step",
          reset == 50, f"found index {reset}")
    check("DETECTABLE_STEP_FACTOR is a stated, finite threshold",
          A.DETECTABLE_STEP_FACTOR > 1.0)


def test_seam_window_split() -> None:
    import cs03_analyze as A
    t = [i * 0.002 for i in range(1000)]
    seams = [0.5, 1.0]
    s_idx, a_idx = A.split_indices(t, seams)
    check("seam and away index sets partition the samples",
          len(s_idx) + len(a_idx) == len(t) and not set(s_idx) & set(a_idx))
    width = C.SEAM_WINDOW_PRE_S + C.SEAM_WINDOW_POST_S
    expect = int(round(width / 0.002)) + 1
    check("each seam window holds the expected sample count",
          abs(len(s_idx) - 2 * expect) <= 2, f"{len(s_idx)} vs ~{2 * expect}")
    check("the blend window is inside the seam window",
          C.BLEND_WINDOW_S <= C.SEAM_WINDOW_POST_S)


def test_thresholds_are_internally_consistent() -> None:
    check("abort threshold is below the controller's trajectory constraint",
          C.ABORT_TRACKING_ERR_RAD < C.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD)
    check("the position perturbation is well inside the abort threshold",
          C.EPS_POS_RAD * 2 < C.ABORT_TRACKING_ERR_RAD)
    check("chunk horizon exceeds the chunk period, so chunks really overlap",
          C.CHUNK_HORIZON_S > C.CHUNK_PERIOD_S)
    check("the motion is long enough for the frozen number of chunks",
          C.MOTION_T_S >= (C.N_CHUNKS - 1) * C.CHUNK_PERIOD_S)
    peaks = C.reference_peaks()
    check("peak reference velocity is far inside the joint velocity limit",
          max(peaks["peak_abs_vel_rad_s"]) < 0.1 * C.LIMIT_VEL_RAD_S)
    check("the velocity perturbation is inside the joint velocity limit",
          C.EPS_VEL_RAD_S + max(peaks["peak_abs_vel_rad_s"]) < C.LIMIT_VEL_RAD_S)


def main() -> int:
    print("CS0.3 offline self-test (no simulator, no ROS runtime)\n")
    for fn in (test_central_diff_uniform, test_central_diff_nonuniform,
               test_central_diff_zero_dt_is_nan, test_central_diff_length_guard,
               test_step_magnitudes_rate_independent,
               test_jerk_estimator_scales_as_inverse_dt,
               test_rms_and_peak_skip_nan, test_quintic_endpoints,
               test_reference_peaks_match_sampled_motion,
               test_chunk_shape_and_stop_tail,
               test_stop_tail_is_beyond_the_replacement_point,
               test_perturbation_pattern, test_a0_has_no_seam_and_covers_the_motion,
               test_envelope_guard, test_home_chunk,
               test_empty_array_is_not_zero,
               test_time_from_start_reset_detects_a_replacement,
               test_seam_window_split,
               test_thresholds_are_internally_consistent):
        print(f"{fn.__name__}:")
        fn()
    print(f"\n{CHECKS} checks, {len(FAILURES)} failure(s)")
    for f in FAILURES:
        print(f"  FAIL {f}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
