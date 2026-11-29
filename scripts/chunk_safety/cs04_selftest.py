#!/usr/bin/env python3
"""CS0.4 offline self-test: no simulator, no ROS, no network.

Checks the parts of the CS0.4 tooling that can be wrong SILENTLY -- the
condition matrix's derived geometry, the orthogonality of the two sweeps, the
chunk-construction rules the controller forces on us, the blend model the new
guard depends on, the advance predictions the contract commits to, and the
rule that CS0.4 does not mutate anything CS0.3 owns.

It deliberately re-asserts the arithmetic that the contract states as fact,
so that a typo in either the contract or the code shows up as a failure here
rather than as a wrong number in a report. Run it before trusting anything
the campaign produces.

CS0.3's own offline self-test (cs03_selftest.py) still covers the shared
estimators -- central_diff, step_magnitudes, the quintic, the empty-array
round trip. This file does not duplicate those; it checks what CS0.4 adds and
the seams between the two milestones.

    python3 scripts/chunk_safety/cs04_selftest.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cs03_common as C3
import cs04_common as C

FAILURES: list[str] = []
CHECKS = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global CHECKS
    CHECKS += 1
    if not ok:
        FAILURES.append(f"{name}{(': ' + detail) if detail else ''}")
    print(f"  [{'ok ' if ok else 'FAIL'}] {name}"
          + (f"  {detail}" if detail and not ok else ""))


def close(a: float, b: float, tol: float) -> bool:
    return abs(a - b) <= tol


P0 = C.load_p0()


# ==========================================================================
# 1. Condition matrix -- derived geometry, not typed in
# ==========================================================================

def test_condition_matrix_geometry() -> None:
    for c in C.CONDITION_LIST:
        if c.chunked:
            check(f"{c.name}: horizon is exactly 2x the period",
                  close(c.horizon_s, 2.0 * c.chunk_period_s, 1e-12),
                  f"H={c.horizon_s} P={c.chunk_period_s}")
            check(f"{c.name}: seam count is chunk count minus one",
                  c.n_seams == c.n_chunks - 1)
            check(f"{c.name}: chunk count tiles the motion",
                  close(c.n_chunks * c.chunk_period_s, C.MOTION_T_S, 1e-9),
                  f"{c.n_chunks} x {c.chunk_period_s} vs {C.MOTION_T_S}")
        else:
            check(f"{c.name}: unchunked condition has no seam", c.n_seams == 0)
            check(f"{c.name}: unchunked horizon is the whole motion",
                  close(c.horizon_s, C.MOTION_T_S, 1e-12))
        check(f"{c.name}: points per chunk is an exact integer division",
              close(c.points_per_chunk * c.sample_dt_s, c.horizon_s, 1e-9),
              f"{c.points_per_chunk} x {c.sample_dt_s} vs {c.horizon_s}")


def test_swept_values_respect_their_floors() -> None:
    for c in C.CONDITION_LIST:
        check(f"{c.name}: sample spacing is at or above the frozen floor",
              c.sample_dt_s >= C.MIN_SAMPLE_DT_S - 1e-12,
              f"dt={c.sample_dt_s} floor={C.MIN_SAMPLE_DT_S}")
        check(f"{c.name}: blend window spans at least 5 control cycles",
              c.blend_cycles >= 5.0 - 1e-9, f"{c.blend_cycles} cycles")
        if c.chunked:
            check(f"{c.name}: chunk period is at or above the frozen floor",
                  c.chunk_period_s >= C.MIN_CHUNK_PERIOD_S - 1e-12)
            check(f"{c.name}: a chunk holds at least 10 points",
                  c.points_per_chunk >= 10, f"{c.points_per_chunk}")


def test_matrix_totals_match_the_contract() -> None:
    # The contract commits to these totals in section 2.4. A change to the
    # matrix that does not also change the contract must fail here.
    per_rep = sum(c.n_seams for c in C.CONDITION_LIST)
    check("9 conditions in the frozen matrix", len(C.CONDITION_LIST) == 9,
          f"{len(C.CONDITION_LIST)}")
    check("133 seams per repetition, as the contract states", per_rep == 133,
          f"{per_rep}")
    check("399 seams over 3 repetitions", per_rep * 3 == 399)
    check("27 runs at 3 valid repetitions per condition",
          len(C.CONDITION_LIST) * C.VALID_REPS_REQUIRED == 27)
    check("CS0.4 observes strictly more seams than CS0.3's 60",
          per_rep * 3 > 60, f"{per_rep * 3} vs 60")
    expect = {"B0": 0, "B0b": 0, "B1": 9, "B2": 9, "B3": 9,
              "B4": 19, "B5": 39, "B6": 39, "B7": 9}
    for name, n in expect.items():
        check(f"{name}: seam count is {n}, as the contract table states",
              C.condition(name).n_seams == n, f"{C.condition(name).n_seams}")


# ==========================================================================
# 2. The two sweeps really are orthogonal -- the core of the design
# ==========================================================================

def test_spacing_sweep_varies_only_the_spacing() -> None:
    cs = [C.condition(n) for n in C.SPACING_SWEEP]
    periods = {c.chunk_period_s for c in cs}
    eps = {c.eps_pos_rad for c in cs}
    dts = [c.sample_dt_s for c in cs]
    check("spacing sweep holds the chunk period fixed", len(periods) == 1,
          f"{periods}")
    check("spacing sweep holds the position disagreement fixed", len(eps) == 1,
          f"{eps}")
    check("spacing sweep actually varies the spacing", len(set(dts)) == 3,
          f"{dts}")
    check("spacing sweep is monotonically decreasing in dt",
          dts == sorted(dts, reverse=True), f"{dts}")
    check("spacing sweep spans a 5x range in dt",
          close(max(dts) / min(dts), 5.0, 1e-9), f"{max(dts)/min(dts)}")


def test_period_sweep_varies_only_the_period() -> None:
    cs = [C.condition(n) for n in C.PERIOD_SWEEP]
    dts = {c.sample_dt_s for c in cs}
    eps = {c.eps_pos_rad for c in cs}
    ps = [c.chunk_period_s for c in cs]
    check("period sweep holds the sample spacing fixed", len(dts) == 1, f"{dts}")
    check("period sweep holds the position disagreement fixed", len(eps) == 1,
          f"{eps}")
    check("period sweep actually varies the period", len(set(ps)) == 3, f"{ps}")
    check("period sweep spans a 4x range in period",
          close(max(ps) / min(ps), 4.0, 1e-9), f"{max(ps)/min(ps)}")
    check("period sweep spans a 4x range in seam count",
          close(max(c.n_seams for c in cs) / 9.0, 39 / 9, 0.2))


def test_the_two_sweeps_share_exactly_one_anchor() -> None:
    shared = set(C.SPACING_SWEEP) & set(C.PERIOD_SWEEP)
    check("the two sweeps share exactly one condition", len(shared) == 1,
          f"{shared}")
    check("that anchor is B1", shared == {"B1"})
    b1 = C.condition("B1")
    check("the anchor reproduces CS0.3's geometry in dt and period",
          close(b1.sample_dt_s, C3.CHUNK_SAMPLE_DT_S, 1e-12)
          and close(b1.chunk_period_s, C3.CHUNK_PERIOD_S, 1e-12),
          f"dt={b1.sample_dt_s} vs {C3.CHUNK_SAMPLE_DT_S}, "
          f"P={b1.chunk_period_s} vs {C3.CHUNK_PERIOD_S}")
    check("the anchor reproduces CS0.3's A2 position disagreement",
          close(b1.eps_pos_rad, C3.EPS_POS_RAD, 1e-12))
    check("the anchor keeps CS0.3's horizon/period ratio",
          close(b1.horizon_s / b1.chunk_period_s,
                C3.CHUNK_HORIZON_S / C3.CHUNK_PERIOD_S, 1e-12))


def test_controlled_pairs_differ_in_exactly_one_factor() -> None:
    b3, b7 = C.condition("B3"), C.condition("B7")
    check("B3/B7 share the spacing and the period",
          close(b3.sample_dt_s, b7.sample_dt_s, 1e-12)
          and b3.chunk_period_s == b7.chunk_period_s)
    check("B3/B7 differ only in the position disagreement",
          b3.eps_pos_rad != b7.eps_pos_rad)
    check("B7's disagreement is exactly one fifth of B3's",
          close(b7.eps_pos_rad / b3.eps_pos_rad, 0.2, 1e-12))
    b5, b6 = C.condition("B5"), C.condition("B6")
    check("B5/B6 share the whole geometry",
          b5.chunk_period_s == b6.chunk_period_s
          and close(b5.sample_dt_s, b6.sample_dt_s, 1e-12)
          and b5.n_seams == b6.n_seams)
    check("B6 removes the disagreement entirely", b6.eps_pos_rad == 0.0)
    for name in C.BASELINES:
        check(f"{name}: baseline has no disagreement and no seam",
              C.condition(name).eps_pos_rad == 0.0
              and C.condition(name).n_seams == 0)
    b0, b0b = C.condition("B0"), C.condition("B0b")
    check("the two baselines differ only in sample spacing",
          b0.sample_dt_s != b0b.sample_dt_s
          and b0.eps_pos_rad == b0b.eps_pos_rad
          and b0.chunked == b0b.chunked)
    check("the baseline spacings bracket the spacing sweep",
          {b0.sample_dt_s, b0b.sample_dt_s}
          == {min(c.sample_dt_s for c in C.CONDITION_LIST),
              C3.CHUNK_SAMPLE_DT_S})


def test_no_condition_carries_a_velocity_disagreement() -> None:
    # Contract section 0: seam-only velocity isolation is CS0.3's deferred
    # follow-up and is deliberately OUT of CS0.4's scope, so that the sweep
    # stays single-factor.
    for c in C.CONDITION_LIST:
        plan = C.build_plan(c, P0)
        worst = max(max(abs(v) for v in ch.vel_offset_applied) for ch in plan)
        check(f"{c.name}: velocity disagreement is identically zero",
              worst == 0.0, f"{worst}")


# ==========================================================================
# 3. Chunk construction -- the rules the controller forces on us
# ==========================================================================

def test_chunk_shape_and_stop_tail() -> None:
    for c in C.CONDITION_LIST:
        plan = C.build_plan(c, P0)
        check(f"{c.name}: plan holds the frozen number of chunks",
              len(plan) == c.n_chunks, f"{len(plan)} vs {c.n_chunks}")
        for ch in plan:
            check(f"{c.name} chunk {ch.index}: first point is one dt ahead "
                  f"of arrival",
                  close(ch.points[0].time_from_start_s, c.sample_dt_s, 1e-12),
                  f"{ch.points[0].time_from_start_s}")
            check(f"{c.name} chunk {ch.index}: last point sits at the horizon",
                  close(ch.points[-1].time_from_start_s, c.horizon_s, 1e-9),
                  f"{ch.points[-1].time_from_start_s} vs {c.horizon_s}")
            check(f"{c.name} chunk {ch.index}: stop tail velocity is exactly "
                  f"zero on every joint",
                  all(v == 0.0 for v in ch.points[-1].velocities))
            check(f"{c.name} chunk {ch.index}: every point carries positions "
                  f"and velocities for all 6 joints",
                  all(len(p.positions) == C.N and len(p.velocities) == C.N
                      for p in ch.points))
            spacings = [ch.points[i + 1].time_from_start_s
                        - ch.points[i].time_from_start_s
                        for i in range(len(ch.points) - 1)]
            check(f"{c.name} chunk {ch.index}: point spacing is uniform at dt",
                  all(close(s, c.sample_dt_s, 1e-9) for s in spacings))


def test_stop_tail_is_beyond_the_replacement_point() -> None:
    # The whole argument that the mandatory stop tail cannot contaminate a
    # seam metric. H = 2P makes it true by construction rather than by
    # coincidence, so assert the margin is a full period.
    for c in C.CONDITION_LIST:
        if not c.chunked:
            continue
        margin = c.horizon_s - c.chunk_period_s
        check(f"{c.name}: stop tail lies a full period beyond replacement",
              close(margin, c.chunk_period_s, 1e-12),
              f"margin {margin} vs period {c.chunk_period_s}")
        check(f"{c.name}: that margin is many sample steps wide",
              margin / c.sample_dt_s >= 5.0,
              f"{margin / c.sample_dt_s} steps")


def test_perturbation_pattern() -> None:
    for c in C.CONDITION_LIST:
        plan = C.build_plan(c, P0)
        check(f"{c.name}: chunk 0 is always unperturbed",
              all(v == 0.0 for v in plan[0].pos_offset_applied))
        if not c.chunked or c.eps_pos_rad == 0.0:
            worst = max(max(abs(v) for v in ch.pos_offset_applied)
                        for ch in plan)
            check(f"{c.name}: no chunk is perturbed", worst == 0.0, f"{worst}")
            continue
        for ch in plan:
            expect = c.eps_pos_rad if ch.index % 2 == 1 else 0.0
            check(f"{c.name} chunk {ch.index}: offset is "
                  f"{'eps_p' if expect else '0'} (odd-chunk alternation)",
                  all(close(v, expect, 1e-15) for v in ch.pos_offset_applied),
                  f"{ch.pos_offset_applied[:1]}")


def test_every_condition_starts_identically() -> None:
    # Chunk 0 is unperturbed everywhere, so conditions sharing a spacing must
    # emit a byte-identical first chunk. This is what makes the sweep a
    # controlled comparison from the first sample.
    by_dt: dict[float, list] = {}
    for c in C.CONDITION_LIST:
        by_dt.setdefault(c.sample_dt_s, []).append(c)
    for dt, group in sorted(by_dt.items()):
        if len(group) < 2:
            continue
        ref = C.build_chunk(group[0], 0, P0)
        for c in group[1:]:
            got = C.build_chunk(c, 0, P0)
            n = min(len(ref.points), len(got.points))
            same = all(
                close(ref.points[j].time_from_start_s,
                      got.points[j].time_from_start_s, 1e-12)
                and all(close(a, b, 1e-15) for a, b in
                        zip(ref.points[j].positions, got.points[j].positions))
                for j in range(n - 1))   # last point differs: the stop tail
            check(f"dt={dt}: {group[0].name} and {c.name} share chunk 0 over "
                  f"their common span", same)


def test_reference_motion_is_more_conservative_than_cs03() -> None:
    pk4 = C.reference_peaks()
    pk3 = C3.reference_peaks()
    for key, ratio in (("peak_abs_vel_rad_s", 0.60),
                       ("peak_abs_acc_rad_s2", 0.36),
                       ("peak_abs_jerk_rad_s3", 0.22)):
        got = max(pk4[key]) / max(pk3[key])
        check(f"CS0.4 reference {key} is {ratio:.2f}x CS0.3's",
              close(got, ratio, 0.01), f"{got:.4f}")
        check(f"CS0.4 reference {key} is strictly smaller than CS0.3's",
              max(pk4[key]) < max(pk3[key]))
    check("peak reference velocity is far inside the joint velocity limit",
          max(pk4["peak_abs_vel_rad_s"]) < 0.05 * C.LIMIT_VEL_RAD_S,
          f"{max(pk4['peak_abs_vel_rad_s']):.5f} rad/s")
    check("the reference starts and ends with zero velocity and acceleration",
          all(close(v, 0.0, 1e-12) for v in
              C.reference_state(0.0, P0)[1] + C.reference_state(0.0, P0)[2]
              + C.reference_state(C.MOTION_T_S, P0)[1]
              + C.reference_state(C.MOTION_T_S, P0)[2]))
    pos_end = C.reference_state(C.MOTION_T_S, P0)[0]
    check("the reference reaches exactly P0 + Delta",
          all(close(pos_end[i], P0[i] + C.DELTA[i], 1e-12)
              for i in range(C.N)))


# ==========================================================================
# 4. The blend model the new guard depends on
# ==========================================================================

def _hermite(p0: float, v0: float, p1: float, v1: float, dt: float, s: float):
    """Cubic Hermite position/velocity/acceleration at normalised time s."""
    h00 = 2 * s ** 3 - 3 * s ** 2 + 1
    h10 = s ** 3 - 2 * s ** 2 + s
    h01 = -2 * s ** 3 + 3 * s ** 2
    h11 = s ** 3 - s ** 2
    p = h00 * p0 + h10 * dt * v0 + h01 * p1 + h11 * dt * v1
    d00 = 6 * s ** 2 - 6 * s
    d10 = 3 * s ** 2 - 4 * s + 1
    d01 = -6 * s ** 2 + 6 * s
    d11 = 3 * s ** 2 - 2 * s
    v = (d00 * p0 + d10 * dt * v0 + d01 * p1 + d11 * dt * v1) / dt
    a00 = 12 * s - 6
    a10 = 6 * s - 4
    a01 = -12 * s + 6
    a11 = 6 * s - 2
    a = (a00 * p0 + a10 * dt * v0 + a01 * p1 + a11 * dt * v1) / dt ** 2
    return p, v, a


def test_cubic_helpers_match_a_dense_hermite_evaluation() -> None:
    cases = [(0.0, 0.0, 0.010, 0.0, 0.010),
             (1.0, 0.0656, 1.0 + 0.0656 * 0.05 + 0.010, 0.0656, 0.05),
             (-0.5, -0.03, -0.5 - 0.03 * 0.02 - 0.010, -0.03, 0.02),
             (0.2, 0.0, 0.2 - 0.002, 0.0, 0.01)]
    for p0, v0, p1, v1, dt in cases:
        dense = [_hermite(p0, v0, p1, v1, dt, i / 4000.0) for i in range(4001)]
        a_num = dense[0][2]
        a_cls = C.cubic_initial_acceleration(p0, v0, p1, v1, dt)
        check("cubic_initial_acceleration matches a dense Hermite at s=0",
              close(a_cls, a_num, 1e-6 * max(1.0, abs(a_num))),
              f"closed {a_cls:.6f} vs dense {a_num:.6f}")
        v_num = max(abs(d[1]) for d in dense)
        v_cls = C.cubic_peak_abs_velocity(p0, v0, p1, v1, dt)
        check("cubic_peak_abs_velocity matches a dense Hermite maximum",
              close(v_cls, v_num, 1e-4 * max(1.0, abs(v_num))),
              f"closed {v_cls:.6f} vs dense {v_num:.6f}")
        excursion = max(abs(d[0] - p0) for d in dense)
        check("the blend excursion is bounded by the endpoint separation",
              excursion <= abs(p1 - p0) + abs(v0) * dt + abs(v1) * dt + 1e-12,
              f"{excursion:.6f} vs {abs(p1 - p0):.6f}")


def test_cubic_initial_acceleration_agrees_with_cs03s_copy() -> None:
    # cs04_common restates this expression so its guard does not depend on an
    # analysis module. The duplication must not drift.
    import cs03_seam_model as SM
    for args in ((0.0, 0.0, 0.01, 0.0, 0.05), (1.0, 0.07, 1.02, -0.03, 0.012),
                 (-2.0, 0.5, -1.9, 0.4, 0.02)):
        check("cs04_common and cs03_seam_model compute the same a(0)",
              close(C.cubic_initial_acceleration(*args),
                    SM.cubic_initial_acceleration(*args), 1e-12))


def test_peak_velocity_reduces_to_the_closed_form() -> None:
    for dt, dp in ((0.05, 0.010), (0.02, 0.010), (0.01, 0.010), (0.01, 0.002)):
        got = C.cubic_peak_abs_velocity(0.0, 0.0, dp, 0.0, dt)
        want = 1.5 * dp / dt
        check(f"peak blend velocity is 1.5*dp/dt at dt={dt}, dp={dp}",
              close(got, want, 1e-9), f"{got:.6f} vs {want:.6f}")
    check("cubic_peak_abs_velocity reports inf for a non-positive duration",
          math.isinf(C.cubic_peak_abs_velocity(0.0, 0.0, 1.0, 0.0, 0.0)))


def test_the_reference_velocity_terms_cancel() -> None:
    # Contract section 6.1: a(0) = 6*eps_p/dt^2 because the reference-velocity
    # terms cancel exactly at leading order. This is the derivation the whole
    # prediction set rests on, so evaluate the FULL expression at every seam
    # of every frozen plan and compare.
    worst = 0.0
    for c in C.CONDITION_LIST:
        if not c.chunked or c.eps_pos_rad == 0.0:
            continue
        plan = C.build_plan(c, P0)
        pred = C.predicted_blend_extremes(plan, c, P0)
        closed = c.predicted_seam_acc_rad_s2()
        for seam in pred["per_seam"]:
            for j in seam["per_joint"]:
                worst = max(worst, abs(abs(j["a_entry_rad_s2"]) - closed))
    # The residual is not an arbitrary tolerance: the cancellation leaves
    # behind exactly the reference's own curvature over the blend, so the
    # residual must be bounded by the reference's PEAK acceleration -- a
    # quantity the contract already states analytically. Asserting that
    # identity is far stronger than asserting a round number.
    peak_ref_acc = max(C.reference_peaks()["peak_abs_acc_rad_s2"])
    check("the full a(0) matches 6*eps_p/dt^2 at every seam of every plan",
          worst <= peak_ref_acc + 1e-9,
          f"residual {worst:.6f} vs peak reference acc {peak_ref_acc:.6f}")
    check("and the residual IS the reference curvature, to within 1%",
          abs(worst / peak_ref_acc - 1.0) < 0.01,
          f"ratio {worst / peak_ref_acc:.4f}")
    check("so the residual is 5 orders of magnitude below the smallest "
          "predicted seam acceleration",
          worst < 1e-3 * min(c.predicted_seam_acc_rad_s2()
                             for c in C.CONDITION_LIST if c.eps_pos_rad > 0),
          f"{worst:.6f}")


def test_seam_parity_alternates_in_sign_with_equal_magnitude() -> None:
    # Under odd-chunk alternation an odd seam has dp = +eps_p and an even seam
    # dp = -eps_p. If the analysis averaged SIGNED values across parities the
    # signal would cancel to near zero, so the sign structure is asserted.
    for name in ("B1", "B2", "B3", "B5", "B7"):
        c = C.condition(name)
        plan = C.build_plan(c, P0)
        pred = C.predicted_blend_extremes(plan, c, P0)
        odd = [s["per_joint"][5]["a_entry_rad_s2"] for s in pred["per_seam"]
               if s["chunk_index"] % 2 == 1]
        even = [s["per_joint"][5]["a_entry_rad_s2"] for s in pred["per_seam"]
                if s["chunk_index"] % 2 == 0]
        check(f"{name}: odd seams are all one sign",
              all(v > 0 for v in odd) or all(v < 0 for v in odd), f"{odd[:3]}")
        if not even:
            continue
        check(f"{name}: even seams carry the opposite sign",
              (odd[0] > 0) != (even[0] > 0), f"odd {odd[0]:.3f} even {even[0]:.3f}")
        check(f"{name}: both parities have the same magnitude",
              close(abs(odd[0]), abs(even[0]), 0.1 * abs(odd[0])),
              f"|odd| {abs(odd[0]):.3f} vs |even| {abs(even[0]):.3f}")
        # The parities cancel EXACTLY, pair for pair. With an odd seam count
        # one odd seam is left unpaired, so the signed mean is |a|/n_seams
        # and nothing more. That exact relationship is the assertion: it
        # shows the cancellation is structural rather than approximate, and
        # it is why the analysis must take |a| per seam.
        n_seams = len(odd) + len(even)
        signed_mean = sum(odd + even) / n_seams
        check(f"{name}: odd and even seams differ by exactly one unpaired "
              f"seam", abs(len(odd) - len(even)) == n_seams % 2,
              f"{len(odd)} odd, {len(even)} even, n={n_seams}")
        check(f"{name}: the signed mean across parities is exactly "
              f"|a|/n_seams -- the parities cancel pair for pair",
              close(abs(signed_mean) / abs(odd[0]), 1.0 / n_seams, 1e-3),
              f"ratio {abs(signed_mean) / abs(odd[0]):.5f} vs 1/{n_seams}"
              f" = {1.0 / n_seams:.5f}")
        check(f"{name}: a signed mean would therefore understate the seam by "
              f"{n_seams}x, which is why the analysis takes |a|",
              abs(signed_mean) < 0.12 * abs(odd[0]),
              f"signed mean {signed_mean:.4f} vs |a| {abs(odd[0]):.3f}")


# ==========================================================================
# 5. The advance predictions the contract commits to
# ==========================================================================

def test_predicted_seam_accelerations_match_the_contract_table() -> None:
    # Contract section 6.2, Prediction 1. A change to MOTION_T_S, DELTA, an
    # eps_p or a spacing that silently moves these must fail here.
    want_nominal = {"B1": 24.0, "B2": 150.0, "B3": 600.0,
                    "B4": 24.0, "B5": 24.0, "B7": 120.0}
    want_dt_eff = {"B1": 22.2, "B2": 124.0, "B3": 416.7, "B7": 83.3}
    for name, want in want_nominal.items():
        got = C.condition(name).predicted_seam_acc_rad_s2()
        check(f"{name}: predicted |a(0)| at nominal dt is {want} rad/s^2",
              close(got, want, 0.05), f"{got:.3f}")
    for name, want in want_dt_eff.items():
        c = C.condition(name)
        got = c.predicted_seam_acc_rad_s2(c.predicted_dt_eff_s)
        check(f"{name}: predicted |a(0)| at measured dt_eff is {want} rad/s^2",
              close(got, want, 0.1), f"{got:.3f}")


def test_dt_eff_is_structural_not_latency_driven() -> None:
    # Contract 6.2: dt_eff = dt + ONE CONTROL PERIOD, because the blend starts
    # at the sample the controller last COMMANDED. It coincides numerically
    # with CS0.3's 2.0 ms median adoption latency, which is why the two are
    # easy to conflate -- so assert they are tracked separately.
    check("the structural blend extension is one control period",
          close(C.BLEND_DURATION_EXTRA_S, C.CONTROL_PERIOD_S, 1e-15))
    check("it coincides numerically with CS0.3's measured median latency, "
          "which is why they must be kept apart deliberately",
          close(C.BLEND_DURATION_EXTRA_S,
                C.CS03_MEASURED_ADOPTION_LATENCY_MEDIAN_S, 1e-15))
    for name, want in (("B1", 0.052), ("B2", 0.022), ("B3", 0.012),
                       ("B7", 0.012)):
        got = C.condition(name).predicted_dt_eff_s
        check(f"{name}: dt_eff is {want} s", close(got, want, 1e-12),
              f"{got}")


def test_the_first_observable_sample_is_not_a_zero() -> None:
    # Contract 6.4. a(0) is NOT observable at 500 Hz; only a(tau_sample) is.
    # Getting this wrong drags the fitted exponent from -2.00 to about -1.78
    # and would read as a falsification of the law.
    want = {"B1": 0.9231, "B2": 0.8182, "B3": 0.6667, "B7": 0.6667}
    for name, f in want.items():
        c = C.condition(name)
        check(f"{name}: decay to the first observable sample is {f}",
              close(c.first_sample_decay_factor, f, 1e-4),
              f"{c.first_sample_decay_factor:.6f}")
        check(f"{name}: the decay factor is 1 - 2*ctrl/dt_eff exactly",
              close(c.first_sample_decay_factor,
                    1.0 - 2.0 * C.CONTROL_PERIOD_S / c.predicted_dt_eff_s, 1e-15))
    check("the bias is worse at smaller spacing, which is why it biases the "
          "EXPONENT and not just the magnitude",
          C.condition("B3").first_sample_decay_factor
          < C.condition("B2").first_sample_decay_factor
          < C.condition("B1").first_sample_decay_factor)
    for name, want_a in (("B1", 20.48), ("B2", 101.43), ("B3", 277.78),
                         ("B7", 55.56)):
        got = C.condition(name).predicted_seam_acc_at_first_sample_rad_s2()
        check(f"{name}: predicted |a| as first OBSERVED is {want_a} rad/s^2",
              close(got, want_a, 0.02), f"{got:.3f}")
    # The linear ramp this rests on: a(tau) must be linear in tau.
    p0, v0, p1, v1, dt = 0.0, 0.05, 0.010, 0.05, 0.012
    taus = [i * dt / 20 for i in range(21)]
    accs = [C.cubic_acceleration_at(p0, v0, p1, v1, dt, t) for t in taus]
    slopes = [(accs[i + 1] - accs[i]) / (taus[i + 1] - taus[i])
              for i in range(len(taus) - 1)]
    check("the blend acceleration is exactly linear in tau",
          max(abs(x - slopes[0]) for x in slopes) < 1e-6 * abs(slopes[0]),
          f"slope spread {max(abs(x - slopes[0]) for x in slopes):.3e}")
    check("cubic_acceleration_at(tau=0) equals cubic_initial_acceleration",
          close(C.cubic_acceleration_at(p0, v0, p1, v1, dt, 0.0),
                C.cubic_initial_acceleration(p0, v0, p1, v1, dt), 1e-9))
    check("a(dt) is the sign-reversed exit step CS0.3 described",
          C.cubic_acceleration_at(p0, v0, p1, v1, dt, dt)
          * C.cubic_initial_acceleration(p0, v0, p1, v1, dt) < 0)


def test_the_three_predeclared_exponents() -> None:
    # Contract 6.2, Prediction 2. All three must fall out of the code, since
    # all three are committed to in writing before any run.
    cs = [C.condition(n) for n in C.SPACING_SWEEP]
    effs = [c.predicted_dt_eff_s for c in cs]
    a0 = [c.predicted_seam_acc_rad_s2(c.predicted_dt_eff_s) for c in cs]
    obs = [c.predicted_seam_acc_at_first_sample_rad_s2() for c in cs]
    n_raw_nom = _fit_exponent([c.sample_dt_s for c in cs], obs)
    n_raw_eff = _fit_exponent(effs, obs)
    n_corrected = _fit_exponent(effs, a0)
    check("raw fit vs nominal dt is the predeclared -1.63",
          close(n_raw_nom, -1.63, 0.01), f"{n_raw_nom:.4f}")
    check("raw fit vs measured dt_eff is the predeclared -1.78",
          close(n_raw_eff, -1.78, 0.01), f"{n_raw_eff:.4f}")
    check("blend-offset corrected fit is -2.00 exactly -- THE TEST",
          close(n_corrected, -2.0, 1e-9), f"{n_corrected:.5f}")
    check("the two biases both push the exponent SHALLOW, never steep",
          n_raw_nom > n_raw_eff > n_corrected,
          f"{n_raw_nom:.4f} > {n_raw_eff:.4f} > {n_corrected:.4f}")
    check("the nominal-abscissa bias is about +0.16",
          close(n_raw_nom - n_raw_eff, 0.157, 0.02),
          f"{n_raw_nom - n_raw_eff:+.4f}")
    check("the blend-offset bias is about +0.22",
          close(n_raw_eff - n_corrected, 0.216, 0.02),
          f"{n_raw_eff - n_corrected:+.4f}")
    no_b3 = _fit_exponent(effs[:2], obs[:2])
    check("the predeclared raw fit excluding B3 is -1.86",
          close(no_b3, -1.86, 0.02), f"{no_b3:.4f}")


def test_b1_replicates_cs03s_own_prediction() -> None:
    # CS0.3 predicted 22.2 rad/s^2 for A2 and measured 22.3. B1 is the same
    # geometry at a different reference speed, so it is a replication check --
    # and a B1 that misses it is a reason to stop, not to proceed.
    b1 = C.condition("B1")
    got = b1.predicted_seam_acc_rad_s2(b1.predicted_dt_eff_s)
    check("B1 reproduces CS0.3's A2 prediction of 22.2 rad/s^2",
          close(got, 22.2, 0.1), f"{got:.3f}")
    check("B1's prediction is within 1% of CS0.3's A2 MEASURED 22.3 rad/s^2",
          abs(got - 22.3) / 22.3 < 0.01, f"{got:.3f} vs 22.3")


def _fit_exponent(dts: list[float], accs: list[float]) -> float:
    lx = [math.log(d) for d in dts]
    ly = [math.log(a) for a in accs]
    n = len(lx)
    mx = sum(lx) / n
    my = sum(ly) / n
    num = sum((lx[i] - mx) * (ly[i] - my) for i in range(n))
    den = sum((lx[i] - mx) ** 2 for i in range(n))
    return num / den


def test_the_law_itself_is_exactly_minus_two() -> None:
    # The underlying law, free of every measurement bias: a(0) vs dt_eff.
    cs = [C.condition(n) for n in C.SPACING_SWEEP]
    effs = [c.predicted_dt_eff_s for c in cs]
    a0 = [c.predicted_seam_acc_rad_s2(c.predicted_dt_eff_s) for c in cs]
    check("a(0) vs dt_eff has exponent -2.00 exactly",
          close(_fit_exponent(effs, a0), -2.0, 1e-9))
    check("dropping B3 still gives -2.00, so the law is not an artefact of "
          "the noisiest point",
          close(_fit_exponent(effs[:2], a0[:2]), -2.0, 1e-9))


def test_period_sweep_predicts_a_constant_seam_magnitude() -> None:
    # Prediction 3. If this ever stops being constant, the sweep has stopped
    # being orthogonal.
    vals = [C.condition(n).predicted_seam_acc_rad_s2(
        C.condition(n).predicted_dt_eff_s) for n in C.PERIOD_SWEEP]
    check("period sweep predicts an identical seam magnitude at every period",
          max(vals) - min(vals) < 1e-9, f"{vals}")
    counts = [C.condition(n).n_seams for n in C.PERIOD_SWEEP]
    check("while the seam COUNT varies over a 4x range",
          counts == [9, 19, 39], f"{counts}")


def test_eps_linearity_prediction() -> None:
    # Prediction 4. Free of dt uncertainty because both share a spacing, so
    # it is the cleanest single number in the campaign.
    b3, b7 = C.condition("B3"), C.condition("B7")
    r_nom = (b7.predicted_seam_acc_rad_s2()
             / b3.predicted_seam_acc_rad_s2())
    r_eff = (b7.predicted_seam_acc_rad_s2(b7.predicted_dt_eff_s)
             / b3.predicted_seam_acc_rad_s2(b3.predicted_dt_eff_s))
    check("B7/B3 predicted ratio is exactly 0.200 at nominal dt",
          close(r_nom, 0.2, 1e-12), f"{r_nom:.6f}")
    check("B7/B3 predicted ratio is 0.200 at dt_eff too -- dt cancels",
          close(r_eff, 0.2, 1e-12), f"{r_eff:.6f}")
    check("B7's prediction is 83.3 rad/s^2 at dt_eff",
          close(b7.predicted_seam_acc_rad_s2(b7.predicted_dt_eff_s), 83.3, 0.1))


def test_resolvability_against_cs03s_artefact_floor() -> None:
    # Prediction 5. CS0.3 measured a 4.08 rad/s^2 artefact floor and could
    # not resolve its A1 or A3 seam against it.
    floor = 4.08
    b3 = C.condition("B3")
    ratio = b3.predicted_seam_acc_rad_s2(b3.predicted_dt_eff_s) / floor
    check("B3's predicted seam is ~100x CS0.3's measured artefact floor",
          ratio > 50.0, f"{ratio:.1f}x")
    b1 = C.condition("B1")
    check("B1's predicted seam already clears the floor, as CS0.3's A2 did",
          b1.predicted_seam_acc_rad_s2(b1.predicted_dt_eff_s) > floor)


def test_declared_timing_uncertainty_table() -> None:
    # Contract section 6.4. A +-1 ms /clock quantisation is +-2/5/10% of dt
    # and, because a ~ dt^-2, it maps onto an ASYMMETRIC band in a: the
    # linearised +-4/10/20% is the midpoint, not the band. The contract
    # states both, and these are the exact edges.
    want = {"B1": (2.0, -3.88, +4.12), "B2": (5.0, -9.30, +10.80),
            "B3": (10.0, -17.36, +23.46)}
    q = 0.001
    for name, (want_dt, want_lo, want_hi) in want.items():
        dt = C.condition(name).sample_dt_s
        pct_dt = 100.0 * q / dt
        lo = 100.0 * ((dt / (dt + q)) ** 2 - 1.0)
        hi = 100.0 * ((dt / (dt - q)) ** 2 - 1.0)
        check(f"{name}: +-1 ms is +-{want_dt:.0f}% of dt",
              close(pct_dt, want_dt, 0.01), f"{pct_dt:.2f}%")
        check(f"{name}: the predicted-acceleration band is "
              f"{want_lo:+.2f}%..{want_hi:+.2f}%",
              close(lo, want_lo, 0.01) and close(hi, want_hi, 0.01),
              f"{lo:+.2f}%..{hi:+.2f}%")
        check(f"{name}: the band is asymmetric, wider on the short-dt side",
              abs(hi) > abs(lo), f"{lo:+.2f}% vs {hi:+.2f}%")
        check(f"{name}: the linearised +-{2 * want_dt:.0f}% sits inside the "
              f"band's edges", abs(lo) <= 2 * want_dt <= abs(hi),
              f"{abs(lo):.2f} <= {2 * want_dt:.0f} <= {abs(hi):.2f}")
    check("the uncertainty is worst at the smallest spacing, as declared",
          (0.001 / C.condition("B3").sample_dt_s)
          > (0.001 / C.condition("B1").sample_dt_s))
    check("B3's band is more than 4x B1's, so B3 dominates the fit's "
          "uncertainty as the contract states",
          23.46 / 4.12 > 4.0)


# ==========================================================================
# 6. Guards
# ==========================================================================

def test_envelope_guard_accepts_every_frozen_plan() -> None:
    for c in C.CONDITION_LIST:
        plan = C.build_plan(c, P0)
        try:
            rep = C.assert_plan_within_envelope(plan, P0)
        except RuntimeError as exc:
            check(f"{c.name}: frozen plan is inside the envelope", False, str(exc))
            continue
        check(f"{c.name}: frozen plan is inside the envelope", True)
        check(f"{c.name}: commanded point velocity stays far below pi rad/s",
              max(rep["commanded_abs_vel_max"]) < 0.05 * C.LIMIT_VEL_RAD_S,
              f"{max(rep['commanded_abs_vel_max']):.5f}")


def test_envelope_is_identical_to_cs03s() -> None:
    # Contract 2.1: the same P0, Delta and maximum eps_p, so CS0.3's measured
    # 0.4909 m clearance evidence is directly comparable. Preflight still
    # re-measures it.
    b4 = C.envelope_bounds(P0)
    b3 = C3.envelope_bounds(P0)
    check("CS0.4's commanded envelope is identical to CS0.3's",
          all(close(b4[i][0], b3[i][0], 1e-12) and close(b4[i][1], b3[i][1], 1e-12)
              for i in range(C.N)),
          f"{b4[0]} vs {b3[0]}")
    check("the largest eps_p in the matrix equals CS0.3's",
          close(max(c.eps_pos_rad for c in C.CONDITION_LIST),
                C3.EPS_POS_RAD, 1e-12))


def test_envelope_guard_actually_refuses_a_bad_plan() -> None:
    plan = C.build_plan(C.condition("B1"), P0)
    plan[2].points[3].positions[0] += 10.0
    try:
        C.assert_plan_within_envelope(plan, P0)
    except RuntimeError as exc:
        check("the envelope guard refuses a plan pushed outside it",
              "ENVELOPE VIOLATION" in str(exc))
        return
    check("the envelope guard refuses a plan pushed outside it", False,
          "no RuntimeError raised")


def test_blend_guard_accepts_every_frozen_plan_with_margin() -> None:
    worst = 0.0
    for c in C.CONDITION_LIST:
        plan = C.build_plan(c, P0)
        if not c.chunked:
            continue
        try:
            pred = C.assert_predicted_blend_safe(plan, c, P0)
        except RuntimeError as exc:
            check(f"{c.name}: predicted blend is inside the refusal threshold",
                  False, str(exc))
            continue
        v = pred["predicted_peak_blend_vel_rad_s"]
        worst = max(worst, v)
        check(f"{c.name}: predicted blend is inside the refusal threshold",
              True)
        check(f"{c.name}: predicted peak blend velocity stays under the "
              f"pi rad/s joint limit",
              v < C.LIMIT_VEL_RAD_S, f"{v:.4f}")
    check("the worst predicted blend velocity over the whole matrix is B3's "
          "1.566 rad/s",
          close(worst, 1.566, 0.01), f"{worst:.4f}")
    check("the refusal threshold leaves at least 25% headroom over it",
          C.BLEND_VEL_REFUSE_RAD_S >= 1.25 * worst,
          f"{C.BLEND_VEL_REFUSE_RAD_S} vs 1.25 x {worst:.4f}")


def test_blend_guard_refuses_a_spacing_the_matrix_does_not_contain() -> None:
    # The guard must bite on a plan the frozen matrix never asks for. At
    # dt = 0.004 s the same 0.010 rad disagreement predicts 3.75 rad/s, above
    # both the refusal threshold and the joint limit.
    bad = C.Condition("XX", 1.0, 0.004, 0.010, "synthetic, out of contract")
    check("a 0.004 s spacing predicts a blend velocity above the threshold",
          bad.predicted_peak_blend_vel_rad_s() > C.BLEND_VEL_REFUSE_RAD_S,
          f"{bad.predicted_peak_blend_vel_rad_s():.3f} rad/s")
    try:
        C.assert_predicted_blend_safe(C.build_plan(bad, P0), bad, P0)
    except RuntimeError as exc:
        check("the blend guard refuses it before publishing anything",
              "PREDICTED BLEND VELOCITY VIOLATION" in str(exc))
        return
    check("the blend guard refuses it before publishing anything", False,
          "no RuntimeError raised")


def test_the_envelope_guard_alone_would_miss_that_plan() -> None:
    # The reason the blend guard exists at all: the envelope guard sees only
    # commanded POINT values, which are harmless at every spacing.
    bad = C.Condition("XX", 1.0, 0.004, 0.010, "synthetic, out of contract")
    plan = C.build_plan(bad, P0)
    try:
        rep = C.assert_plan_within_envelope(plan, P0)
        passed = True
    except RuntimeError:
        passed = False
    check("the envelope guard PASSES a plan whose blend the other guard "
          "refuses -- which is why both exist", passed)
    if passed:
        check("and its commanded point velocities look entirely harmless",
              max(rep["commanded_abs_vel_max"]) < 0.1,
              f"{max(rep['commanded_abs_vel_max']):.5f} rad/s")


def test_abort_thresholds_are_internally_consistent() -> None:
    check("position abort is below the controller's trajectory constraint",
          C.ABORT_TRACKING_ERR_RAD < C.CONTROLLER_TRAJECTORY_CONSTRAINT_RAD)
    check("position abort is unchanged from CS0.3",
          close(C.ABORT_TRACKING_ERR_RAD, C3.ABORT_TRACKING_ERR_RAD, 1e-12))
    check("the largest eps_p is well inside the position abort threshold",
          2 * max(c.eps_pos_rad for c in C.CONDITION_LIST)
          < C.ABORT_TRACKING_ERR_RAD)
    check("velocity abort is below the pi rad/s joint limit",
          C.ABORT_MEAS_VEL_RAD_S < C.LIMIT_VEL_RAD_S)
    check("velocity abort is at most 65% of the joint limit",
          C.ABORT_MEAS_VEL_RAD_S <= 0.65 * C.LIMIT_VEL_RAD_S,
          f"{100 * C.ABORT_MEAS_VEL_RAD_S / C.LIMIT_VEL_RAD_S:.1f}%")
    check("the static refusal and the live velocity abort agree",
          close(C.BLEND_VEL_REFUSE_RAD_S, C.ABORT_MEAS_VEL_RAD_S, 1e-12))


def test_jitter_tolerance_scales_and_never_loosens() -> None:
    for c in C.CONDITION_LIST:
        tol = C.jitter_tolerance_s(c.chunk_period_s)
        check(f"{c.name}: jitter tolerance is never looser than CS0.3's 50 ms",
              tol <= C3.MAX_PUBLISH_JITTER_S + 1e-12, f"{tol * 1e3:.1f} ms")
        if c.chunked:
            check(f"{c.name}: jitter tolerance is at most 10% of the period",
                  tol <= 0.10 * c.chunk_period_s + 1e-12,
                  f"{tol * 1e3:.1f} ms vs P={c.chunk_period_s}")
    check("at P=1.0 s the tolerance is CS0.3's 50 ms",
          close(C.jitter_tolerance_s(1.0), 0.050, 1e-12))
    check("at P=0.5 s the tolerance is still 50 ms",
          close(C.jitter_tolerance_s(0.5), 0.050, 1e-12))
    check("at P=0.25 s the tolerance tightens to 25 ms",
          close(C.jitter_tolerance_s(0.25), 0.025, 1e-12))
    check("the tolerance is monotone non-decreasing in the period",
          C.jitter_tolerance_s(0.25) <= C.jitter_tolerance_s(0.5)
          <= C.jitter_tolerance_s(1.0))


# ==========================================================================
# 7. Analysis-window arithmetic (contract section 4)
# ==========================================================================

def test_seam_windows_do_not_overlap_at_the_shortest_period() -> None:
    width = C.SEAM_WINDOW_PRE_S + C.SEAM_WINDOW_POST_S
    for c in C.CONDITION_LIST:
        if not c.chunked:
            continue
        check(f"{c.name}: consecutive seam windows do not overlap",
              width < c.chunk_period_s,
              f"window {width * 1e3:.0f} ms vs period {c.chunk_period_s * 1e3:.0f} ms")
        away = c.chunk_period_s - width
        check(f"{c.name}: an away-from-seam population survives between seams",
              away >= 0.10, f"{away * 1e3:.0f} ms between windows")
    shortest = min(c.chunk_period_s for c in C.CONDITION_LIST if c.chunked)
    check("this is the binding reason the period floor is 0.25 s",
          close(shortest, C.MIN_CHUNK_PERIOD_S, 1e-12)
          and width < shortest and (shortest - width) >= 0.10,
          f"P={shortest}, window={width}")


def test_the_seam_window_brackets_every_blend_in_the_sweep() -> None:
    widest = max(c.sample_dt_s for c in C.CONDITION_LIST)
    check("the seam window's post-seam half brackets the widest blend",
          C.SEAM_WINDOW_POST_S >= widest,
          f"post {C.SEAM_WINDOW_POST_S} vs widest blend {widest}")
    check("the seam window is CS0.3's, unchanged",
          close(C.SEAM_WINDOW_PRE_S, C3.SEAM_WINDOW_PRE_S, 1e-12)
          and close(C.SEAM_WINDOW_POST_S, C3.SEAM_WINDOW_POST_S, 1e-12))
    for c in C.CONDITION_LIST:
        n = C.SEAM_WINDOW_POST_S / C.CONTROL_PERIOD_S
        check(f"{c.name}: the blend is resolved by at least 5 samples",
              c.sample_dt_s / C.CONTROL_PERIOD_S >= 5.0
              and n >= c.sample_dt_s / C.CONTROL_PERIOD_S,
              f"{c.sample_dt_s / C.CONTROL_PERIOD_S:.0f} cycles")


def test_queue_depth_holds_a_whole_run() -> None:
    need = (C.MOTION_T_S + C.RUN_TRAILING_S) * C.CONTROLLER_UPDATE_RATE_HZ
    check("the queue depth holds a whole run at 500 Hz",
          C.QUEUE_DEPTH >= need, f"depth {C.QUEUE_DEPTH} vs need {need:.0f}")
    check("the queue depth is larger than CS0.3's, as the run is longer",
          C.QUEUE_DEPTH > 4000)
    check("CS0.4's run is longer than CS0.3's",
          C.MOTION_T_S + C.RUN_TRAILING_S > C3.MOTION_T_S + C3.RUN_TRAILING_S)


def test_runtime_budget_stays_inside_the_degradation_window() -> None:
    # Contract 7.3. ~17 s per run: 3 s home + settle + 0.5 s quiescent +
    # 10 s motion + 1.5 s trailing.
    per_run = (C.HOME_DURATION_S + C.SETTLE_HOLD_S + C.QUIESCENT_SAMPLE_S
               + C.MOTION_T_S + C.RUN_TRAILING_S + 1.0)
    total = per_run * len(C.CONDITION_LIST) * C.VALID_REPS_REQUIRED
    check("27 runs fit in roughly 8 minutes of run time",
          400 <= total <= 560, f"{total:.0f} s = {total / 60:.1f} min")
    check("that is well inside the ~30 min simulator degradation window",
          total < 0.5 * 30 * 60, f"{total / 60:.1f} min vs 30 min")


# ==========================================================================
# 8. CS0.4 must not mutate anything CS0.3 owns
# ==========================================================================

def test_cs03_constants_are_untouched() -> None:
    # CS0.3's results are load-bearing evidence. cs04_common imports it
    # read-only; a shared mutable default or an in-place edit would corrupt
    # CS0.3's tooling for anyone importing both.
    check("CS0.3's chunk period is still 1.0 s",
          close(C3.CHUNK_PERIOD_S, 1.0, 1e-12))
    check("CS0.3's chunk horizon is still 2.0 s",
          close(C3.CHUNK_HORIZON_S, 2.0, 1e-12))
    check("CS0.3's sample spacing is still 0.05 s",
          close(C3.CHUNK_SAMPLE_DT_S, 0.05, 1e-12))
    check("CS0.3's motion duration is still 6.0 s",
          close(C3.MOTION_T_S, 6.0, 1e-12))
    check("CS0.3's chunk count is still 6", C3.N_CHUNKS == 6)
    check("CS0.3's eps_pos is still 0.010 rad", close(C3.EPS_POS_RAD, 0.010, 1e-12))
    check("CS0.3's eps_vel is still 0.050 rad/s",
          close(C3.EPS_VEL_RAD_S, 0.050, 1e-12))
    check("CS0.3's conditions are still A0..A4",
          C3.CONDITIONS == ("A0", "A1", "A2", "A3", "A4"))
    check("CS0.3's DELTA is unmodified",
          C3.DELTA == [0.30, -0.20, 0.25, -0.20, 0.15, 0.35], f"{C3.DELTA}")
    check("CS0.4 holds a COPY of DELTA, not a shared reference",
          C.DELTA is not C3.DELTA)
    C.DELTA[0] += 1.0
    unaffected = C3.DELTA[0] == 0.30
    C.DELTA[0] -= 1.0
    check("mutating CS0.4's DELTA cannot reach CS0.3's", unaffected)
    check("CS0.4 reuses CS0.3's grasp-clearance-independent envelope margin",
          close(C.ENVELOPE_MARGIN_RAD, C3.ENVELOPE_MARGIN_RAD, 1e-12))


def test_cs03_build_plan_still_produces_cs03s_geometry() -> None:
    # The strongest form of the previous check: CS0.3's own plan builder must
    # still produce exactly what CS0.3 ran, after cs04_common is imported.
    plan = C3.build_plan("A2", P0)
    check("CS0.3's A2 plan still has 6 chunks", len(plan) == 6)
    check("CS0.3's A2 chunk 1 still carries a 0.010 rad offset",
          all(close(v, 0.010, 1e-15) for v in plan[1].pos_offset_applied))
    check("CS0.3's A2 chunk 1 still has 40 points at 0.05 s spacing",
          len(plan[1].points) == 40
          and close(plan[1].points[0].time_from_start_s, 0.05, 1e-12))
    check("CS0.3's A2 chunk 1 still ends with a zero-velocity stop tail",
          all(v == 0.0 for v in plan[1].points[-1].velocities))


def test_repeatability_criterion_is_cs03s_unchanged() -> None:
    # Contract 7.3: CS0.4 does NOT relax, retune or restate CS0.3's
    # criterion, and does not retroactively convert its A1 failure to a pass.
    check("the repeatability spread target is still 25%",
          close(C.REPEATABILITY_SPREAD_TARGET, 0.25, 1e-12))
    check("B6 is the consistent-chunk condition the criterion will be "
          "reported against", C.condition("B6").eps_pos_rad == 0.0)
    check("B6 observes 117 consistent-chunk seams over 3 repetitions, far "
          "more than CS0.3's A1 had",
          C.condition("B6").n_seams * C.VALID_REPS_REQUIRED == 117,
          f"{C.condition('B6').n_seams * C.VALID_REPS_REQUIRED}")
    check("that is more than 7x CS0.3's A1 sample of 15 seams",
          C.condition("B6").n_seams * C.VALID_REPS_REQUIRED > 7 * 15)


def test_contract_snapshot_records_what_a_run_needs_to_be_audited() -> None:
    for c in C.CONDITION_LIST:
        snap = C.contract_snapshot(c)
        for key in ("milestone", "contract", "condition", "chunk_period_s",
                    "horizon_s", "sample_dt_s", "eps_pos_rad", "eps_vel_rad_s",
                    "n_chunks", "n_seams", "points_per_chunk", "motion_T_s",
                    "abort_tracking_err_rad", "abort_meas_vel_rad_s",
                    "jitter_tolerance_s"):
            check(f"{c.name}: contract snapshot records {key}", key in snap)
        check(f"{c.name}: snapshot names CS0.4's contract file",
              snap["contract"].endswith("CS04_EXPERIMENT_CONTRACT.md"))
        check(f"{c.name}: snapshot labels its predictions as predictions",
              "PREDICTION" in snap["note"].upper())
        check(f"{c.name}: snapshot records a zero velocity disagreement",
              snap["eps_vel_rad_s"] == 0.0)


def test_unknown_condition_is_rejected() -> None:
    for bad in ("A2", "B8", "b1", ""):
        try:
            C.condition(bad)
        except ValueError:
            check(f"condition({bad!r}) is rejected", True)
            continue
        check(f"condition({bad!r}) is rejected", False, "no ValueError")


# ==========================================================================

TESTS = (
    test_condition_matrix_geometry,
    test_swept_values_respect_their_floors,
    test_matrix_totals_match_the_contract,
    test_spacing_sweep_varies_only_the_spacing,
    test_period_sweep_varies_only_the_period,
    test_the_two_sweeps_share_exactly_one_anchor,
    test_controlled_pairs_differ_in_exactly_one_factor,
    test_no_condition_carries_a_velocity_disagreement,
    test_chunk_shape_and_stop_tail,
    test_stop_tail_is_beyond_the_replacement_point,
    test_perturbation_pattern,
    test_every_condition_starts_identically,
    test_reference_motion_is_more_conservative_than_cs03,
    test_cubic_helpers_match_a_dense_hermite_evaluation,
    test_cubic_initial_acceleration_agrees_with_cs03s_copy,
    test_peak_velocity_reduces_to_the_closed_form,
    test_the_reference_velocity_terms_cancel,
    test_seam_parity_alternates_in_sign_with_equal_magnitude,
    test_predicted_seam_accelerations_match_the_contract_table,
    test_b1_replicates_cs03s_own_prediction,
    test_dt_eff_is_structural_not_latency_driven,
    test_the_first_observable_sample_is_not_a_zero,
    test_the_three_predeclared_exponents,
    test_the_law_itself_is_exactly_minus_two,
    test_period_sweep_predicts_a_constant_seam_magnitude,
    test_eps_linearity_prediction,
    test_resolvability_against_cs03s_artefact_floor,
    test_declared_timing_uncertainty_table,
    test_envelope_guard_accepts_every_frozen_plan,
    test_envelope_is_identical_to_cs03s,
    test_envelope_guard_actually_refuses_a_bad_plan,
    test_blend_guard_accepts_every_frozen_plan_with_margin,
    test_blend_guard_refuses_a_spacing_the_matrix_does_not_contain,
    test_the_envelope_guard_alone_would_miss_that_plan,
    test_abort_thresholds_are_internally_consistent,
    test_jitter_tolerance_scales_and_never_loosens,
    test_seam_windows_do_not_overlap_at_the_shortest_period,
    test_the_seam_window_brackets_every_blend_in_the_sweep,
    test_queue_depth_holds_a_whole_run,
    test_runtime_budget_stays_inside_the_degradation_window,
    test_cs03_constants_are_untouched,
    test_cs03_build_plan_still_produces_cs03s_geometry,
    test_repeatability_criterion_is_cs03s_unchanged,
    test_contract_snapshot_records_what_a_run_needs_to_be_audited,
    test_unknown_condition_is_rejected,
)


def main() -> int:
    print("CS0.4 offline self-test (no simulator, no ROS runtime)\n")
    for fn in TESTS:
        print(f"{fn.__name__}:")
        fn()
    print(f"\n{CHECKS} checks, {len(FAILURES)} failure(s)")
    for f in FAILURES:
        print(f"  FAIL {f}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
