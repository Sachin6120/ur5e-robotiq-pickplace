#!/usr/bin/env python3
"""Offline checks for the CS1/CS2 splice, command guard and comparison rule."""

from __future__ import annotations

import copy
import unittest

import numpy as np
from scipy.interpolate import CubicHermiteSpline

import cs03_common as C
import cs12_analyze as A
import cs12_smoothing as S


class SmoothingTests(unittest.TestCase):
    def setUp(self):
        self.p0 = C.load_p0()

    def test_quintic_matches_all_six_boundary_conditions(self):
        p0 = np.asarray(self.p0)
        v0 = np.asarray([.01, -.02, .03, -.04, .05, -.06])
        a0 = np.asarray([.1, -.2, .3, -.4, .5, -.6])
        p1 = p0 + .01
        v1 = -v0
        a1 = -a0
        curve = S.quintic_splice(p0, v0, a0, p1, v1, a1, S.SPLICE_S)
        for t, target in ((0.0, (p0, v0, a0)),
                          (S.SPLICE_S, (p1, v1, a1))):
            for got, want in zip(curve.sample(t), target):
                np.testing.assert_allclose(got, want, atol=1e-12, rtol=0)

    def test_invalid_inputs(self):
        x = np.zeros(6)
        for d in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                S.quintic_splice(x, x, x, x, x, x, d)
        bad = x.copy()
        bad[2] = float("nan")
        with self.assertRaises(ValueError):
            S.quintic_splice(x, x, x, bad, x, x, .25)
        with self.assertRaises(ValueError):
            S.quintic_splice(x[:5], x, x, x, x, x, .25)

    def test_pairs_have_identical_raw_commands_and_common_endpoint(self):
        built = {c: S.build_plan(c, self.p0) for c in S.CONDITIONS}
        for raw, smooth in (("M1", "M2"), ("M3", "M4")):
            a, b = built[raw], built[smooth]
            self.assertEqual([[p.positions for p in ch.points] for ch in a[1]],
                             [[p.positions for p in ch.points] for ch in b[1]])
            self.assertEqual([[p.velocities for p in ch.points] for ch in a[1]],
                             [[p.velocities for p in ch.points] for ch in b[1]])
            for ch_raw, ch_smooth in zip(a[0], b[0]):
                for p_raw, p_smooth in zip(ch_raw.points, ch_smooth.points):
                    if p_raw.time_from_start_s > S.SPLICE_S + 1e-9:
                        self.assertEqual(p_raw.positions, p_smooth.positions)
                        self.assertEqual(p_raw.velocities, p_smooth.velocities)
        target = [p+d for p, d in zip(self.p0, C.DELTA)]
        for plan, _, metadata in built.values():
            self.assertEqual(plan[-1].points[-1].positions, target)
            self.assertTrue(all(m["build_wall_s"] < S.MAX_PLAN_BUILD_S_PER_CHUNK
                                for m in metadata))

    def test_planned_splice_is_c2_and_deterministic(self):
        for cond in ("M2", "M4"):
            first, _, metadata = S.build_plan(cond, self.p0)
            second, _, _ = S.build_plan(cond, self.p0)
            self.assertEqual(S.plan_dict(first), S.plan_dict(second))
            ok, residual = A._continuity({"per_chunk": metadata})
            self.assertTrue(ok)
            self.assertLess(residual, 1e-10)

    def test_interpolated_limit_guard_catches_between_waypoint_overshoot(self):
        # Endpoints are within the bound, but the cubic overshoots between them.
        p = [0.0]*6
        v = [0.0]*6
        v[0] = 2.0
        left = C.ChunkPoint(0.0, p, v)
        right = C.ChunkPoint(0.05, p, v)
        bounds = [(-0.005, 0.005)] + [(-1.0, 1.0)]*5
        with self.assertRaises(ValueError):
            S.validate_cubic_segment(left, right, bounds)
        too_fast = copy.deepcopy(right)
        too_fast.velocities[3] = C.LIMIT_VEL_RAD_S + 0.1
        with self.assertRaises(ValueError):
            S.validate_cubic_segment(left, too_fast, [(-1.0, 1.0)]*6)

    def test_reset_detection_does_not_use_sim_publication_brackets(self):
        cs = dict(ref_tfs=[.016, .0, .002], wall=[9.0, 10.3, 10.5])
        self.assertEqual(A.reset_indices(cs, 10.0), [1])
        self.assertEqual(A.reset_indices(cs, 10.4), [])

    def test_controller_cubic_projection_has_headroom(self):
        # Ideal adoption projection, not a claim about Gazebo execution.
        def worst_first_300_ms(plan):
            peak = 0.0
            for k in range(1, len(plan)):
                outgoing = S._point(plan[k-1], C.CHUNK_PERIOD_S)
                points = [C.ChunkPoint(0.0, outgoing.positions, outgoing.velocities)]
                points += [p for p in plan[k].points if p.time_from_start_s <= .3+1e-9]
                for left, right in zip(points, points[1:]):
                    spline = CubicHermiteSpline(
                        [left.time_from_start_s, right.time_from_start_s],
                        np.stack((left.positions, right.positions)),
                        np.stack((left.velocities, right.velocities)), axis=0)
                    t = np.linspace(left.time_from_start_s, right.time_from_start_s, 51)
                    peak = max(peak, float(np.max(np.abs(spline(t, 2)))))
            return peak
        for raw, smooth in (("M1", "M2"), ("M3", "M4")):
            raw_peak = worst_first_300_ms(S.build_plan(raw, self.p0)[0])
            smooth_peak = worst_first_300_ms(S.build_plan(smooth, self.p0)[0])
            print(f"  ideal controller-cubic {raw}/{smooth}: "
                  f"{raw_peak:.3f}/{smooth_peak:.3f} rad/s^2")
            self.assertLessEqual(smooth_peak, 0.5*raw_peak)

    def test_each_pair_must_reach_half_reduction(self):
        runs = []
        for raw, smooth in (("M1", "M2"), ("M3", "M4")):
            for rep in range(1, 4):
                runs += [dict(condition=raw, repetition=rep, valid=True,
                              peak_seam_abs_ref_acc_rad_s2=20.0),
                         dict(condition=smooth, repetition=rep, valid=True,
                              peak_seam_abs_ref_acc_rad_s2=10.0)]
        self.assertTrue(all(p["pass_reduction"] for p in A.paired_results(runs)))
        runs[-1]["peak_seam_abs_ref_acc_rad_s2"] = 10.01
        self.assertFalse(A.paired_results(runs)[-1]["pass_reduction"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
