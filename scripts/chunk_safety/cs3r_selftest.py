#!/usr/bin/env python3
"""CS3R offline regression: the Z4 initial-transition defect and its fix.

NAMING. **CS3R** recovers **CS3** (virtual keep-out zones), not the historical
**CS0.3** (`cs03_*`). Run before any CS3R live campaign, alongside the
unchanged `cs3_selftest.py`:

    cd scripts/chunk_safety && python3 cs3r_selftest.py

No simulator, no publication, no ROS node. Three things are pinned here:

  * the ORIGINAL Z4 construction is reproduced and REFUSED, so the defect
    cannot come back silently and the frozen campaign's FAIL stays
    explainable from this tree;
  * the CORRECTED construction preserves the near-boundary experiment --
    same six chunks, same -0.055 rad offset, same zone, same thresholds;
  * the analyzer cannot turn an incomplete campaign or an offline
    computation into a live qualification claim.
"""

from __future__ import annotations

import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from scipy.interpolate import CubicHermiteSpline

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cs03_common as C
import cs3_analyze as A
import cs3_campaign as CAMP
import cs3_cases as K
import cs3_dynamics as D
import cs3_filter as F
import cs3_geometry as G

MODEL = G.load_model()
P0 = C.load_p0()
ZONE = F.CS3_ZONE

#: `Z4_rep1`'s recorded `/arm_controller/controller_state` reference
#: velocities, read from
#: evidence/cs3_zones_campaign_20261129_134906/runs/Z4_rep1/
#: Z4_rep1_controller_state.csv at reported `ref_time_from_start` 0.000,
#: 0.002 and 0.004 s. Transcribed here so the comparison survives even if
#: that gitignored evidence directory is not present.
Z4_REP1_MEASURED_REF_VEL = (0.234695, 0.450614, 0.647758)
Z4_REP1_REPORTED_T_S = (0.000, 0.002, 0.004)
Z4_REP1_ABORT_REASON = "reference velocity exceeded 0.5 rad/s at sim 59.778"


def decide(candidate) -> F.Decision:
    return F.evaluate(candidate, ZONE, MODEL, P0)


# --------------------------------------------------------------------------
# The interpolation model itself
# --------------------------------------------------------------------------

class HermiteVelocityModelTests(unittest.TestCase):
    """The bound must be EXACT, so it is checked against dense sampling of
    the same spline implementation the filter uses, and against closed form."""

    def test_endpoints_are_the_commanded_waypoint_velocities(self):
        v0 = [0.01, -0.02, 0.03, -0.04, 0.05, -0.06]
        v1 = [0.07, -0.08, 0.09, -0.10, 0.11, -0.12]
        bound = D.hermite_velocity_bound(P0, v0, [p + 0.001 for p in P0],
                                         v1, 0.05)
        for j in range(6):
            self.assertAlmostEqual(bound["start_abs_vel_rad_s"][j], abs(v0[j]), 12)
            self.assertAlmostEqual(bound["end_abs_vel_rad_s"][j], abs(v1[j]), 12)

    def test_zero_endpoint_velocity_step_has_closed_form_peak(self):
        """A step of delta over h with zero velocity at both ends peaks at
        exactly 1.5*delta/h, at the segment midpoint."""
        step, h = 0.055, 0.05
        bound = D.hermite_velocity_bound(
            P0, [0.0] * 6, [P0[0] - step] + list(P0[1:]), [0.0] * 6, h)
        self.assertAlmostEqual(bound["max_abs_vel_rad_s"], 1.5 * step / h, 10)
        self.assertEqual(bound["max_abs_vel_at"], "interior")
        self.assertAlmostEqual(bound["max_abs_vel_time_s"], h / 2.0, 10)

    def test_exact_bound_is_never_below_a_dense_sampled_maximum(self):
        rng = np.random.default_rng(3)
        for trial in range(40):
            with self.subTest(trial=trial):
                q0 = np.asarray(P0) + rng.normal(0, 0.05, 6)
                q1 = np.asarray(P0) + rng.normal(0, 0.05, 6)
                v0 = rng.normal(0, 0.3, 6)
                v1 = rng.normal(0, 0.3, 6)
                h = float(rng.uniform(0.01, 0.2))
                bound = D.hermite_velocity_bound(q0, v0, q1, v1, h)
                spline = CubicHermiteSpline([0.0, h], np.stack((q0, q1)),
                                            np.stack((v0, v1)), axis=0)
                grid = np.linspace(0.0, h, 20001)
                sampled = float(np.max(np.abs(spline(grid, 1))))
                self.assertGreaterEqual(bound["max_abs_vel_rad_s"],
                                        sampled - 1e-9)
                self.assertLess(bound["max_abs_vel_rad_s"], sampled * 1.0001
                                + 1e-9)

    def test_interior_extremum_is_found_where_sampling_would_straddle_it(self):
        """A 2 ms sampled maximum on a 50 ms segment can miss the peak; the
        closed-form bound cannot. This is why the gate uses the exact value."""
        candidate = K.build_case("Z4", P0)["candidates"][0]
        report = D.trajectory_velocity_bound(candidate.start.positions,
                                             candidate.start.velocities,
                                             candidate.waypoints)
        blend = report["segments"][0]
        self.assertEqual(blend["max_abs_vel_at"], "interior")
        dense = D._dense_max_abs_vel(candidate, candidate.start)
        self.assertGreaterEqual(blend["max_abs_vel_rad_s"], dense)

    def test_degenerate_segments_are_refused_not_guessed(self):
        for bad in (0.0, -0.05, float("nan"), float("inf")):
            with self.subTest(duration=bad):
                with self.assertRaises(ValueError):
                    D.hermite_velocity_bound(P0, [0.0] * 6, P0, [0.0] * 6, bad)
        with self.assertRaises(ValueError):
            D.hermite_velocity_bound(P0[:5], [0.0] * 6, P0, [0.0] * 6, 0.05)
        with self.assertRaises(ValueError):
            D.hermite_velocity_bound(P0, [0.0] * 6, [float("nan")] * 6,
                                     [0.0] * 6, 0.05)


# --------------------------------------------------------------------------
# REGRESSION: reproduce the original Z4 failure and refuse that construction
# --------------------------------------------------------------------------

class OriginalZ4FailureRegressionTests(unittest.TestCase):
    """The frozen Z4 construction aborted the frozen campaign. These tests
    reproduce it offline and require the new gate to refuse it."""

    def setUp(self):
        self.frozen = K.build_case("Z4", P0)                  # recovery=False
        self.chunk0 = self.frozen["candidates"][0]

    def test_frozen_Z4_starts_from_the_unshifted_posture(self):
        """The defect itself: commanded waypoints carry the offset, the
        adoption start state does not."""
        self.assertIsNone(self.frozen["transition"])
        self.assertEqual(list(self.chunk0.start.positions), list(P0))
        self.assertEqual(list(self.chunk0.start.velocities), [0.0] * 6)
        first = self.chunk0.waypoints[0]
        self.assertAlmostEqual(first.time_from_start_s, C.CHUNK_SAMPLE_DT_S, 12)
        step = max(abs(first.positions[j] - P0[j]) for j in range(6))
        self.assertAlmostEqual(step, abs(K.Z4_OFFSET[0]), 4)

    def test_frozen_Z4_predicts_a_reference_velocity_above_the_abort(self):
        report = D.candidate_velocity_bound(self.chunk0, include_jitter=False)
        self.assertAlmostEqual(report["max_abs_vel_rad_s"], 1.650017, 5)
        self.assertEqual(report["max_abs_vel_segment"], "adoption_blend")
        verdict = D.feasibility(report)
        self.assertFalse(verdict["feasible"])
        self.assertEqual(verdict["limit_rad_s"],
                         D.REFERENCE_VELOCITY_ABORT_RAD_S)
        self.assertGreater(verdict["utilisation"], 3.0)

    def test_the_frozen_waypoint_level_guard_cannot_see_the_defect(self):
        """`assert_plan_within_envelope` is unchanged and still passes the
        defective plan: this is the documented reason the new gate exists,
        not a criticism of that guard, which checks something else."""
        record = C.assert_plan_within_envelope(self.frozen["plan"], P0)
        self.assertLess(max(record["commanded_abs_vel_max"]), 0.11)
        self.assertLess(max(record["commanded_abs_vel_max"]),
                        D.REFERENCE_VELOCITY_ABORT_RAD_S)

    def test_the_defective_plan_is_refused_before_publication(self):
        published = [("Z4_chunk0", self.chunk0, False)]
        report = D.live_plan_report("Z4", published)
        self.assertFalse(report["feasible"])
        self.assertEqual(report["infeasible_labels"], ["Z4_chunk0"])
        with self.assertRaises(RuntimeError) as caught:
            D.assert_live_plan_feasible(report)
        message = str(caught.exception)
        self.assertIn("DYNAMIC INFEASIBILITY, nothing published", message)
        self.assertIn("0.5 rad/s", message)

    def test_the_campaign_dynamic_gate_refuses_the_frozen_construction(self):
        offline = CAMP.offline_gate(MODEL, P0, recovery=False)
        self.assertTrue(offline["ok"], offline["failures"])
        dynamics = CAMP.dynamic_gate(P0, offline, recovery=False)
        self.assertFalse(dynamics["ok"])
        self.assertTrue(any("Z4" in failure for failure in dynamics["failures"]),
                        dynamics["failures"])
        self.assertFalse(dynamics["cases"]["Z4"]["feasible"])
        self.assertTrue(dynamics["cases"]["Z0"]["feasible"])
        self.assertTrue(dynamics["cases"]["Z5"]["feasible"])

    def test_model_sits_above_the_measured_abort_ramp(self):
        """Compared with `Z4_rep1`'s three recorded reference velocities, the
        model is 7.0-8.0 % high on every sample: conservative, which is the
        only direction a refusal gate may err in. One run is not a validated
        model; this pins the comparison, nothing more."""
        first = self.chunk0.waypoints[0]
        spline = CubicHermiteSpline(
            [0.0, first.time_from_start_s],
            np.stack((np.asarray(self.chunk0.start.positions, float),
                      np.asarray(first.positions, float))),
            np.stack((np.asarray(self.chunk0.start.velocities, float),
                      np.asarray(first.velocities, float))), axis=0)
        period = 1.0 / C.CONTROLLER_UPDATE_RATE_HZ
        for reported, measured in zip(Z4_REP1_REPORTED_T_S,
                                      Z4_REP1_MEASURED_REF_VEL):
            with self.subTest(reported_t_s=reported):
                modelled = float(np.max(np.abs(
                    spline(reported + period, 1))))
                self.assertGreater(modelled, measured)
                excess = modelled / measured - 1.0
                self.assertGreater(excess, 0.070)
                self.assertLess(excess, 0.080)
        self.assertGreater(1.650017, max(Z4_REP1_MEASURED_REF_VEL),
                           "the abort fired 5.5 ms into a 50 ms segment, so "
                           "the measurement is a lower bound on its peak")


# --------------------------------------------------------------------------
# The correction: a validated quintic prepositioning transition
# --------------------------------------------------------------------------

class PrepositioningTransitionTests(unittest.TestCase):

    def setUp(self):
        self.built = K.build_case("Z4", P0, recovery=True)
        self.transition = self.built["transition"]
        self.shifted = [P0[j] + K.Z4_OFFSET[j] for j in range(6)]

    def test_transition_runs_from_P0_at_rest_to_the_shifted_posture_at_rest(self):
        points = self.transition.points
        self.assertEqual(self.transition.index, K.TRANSITION_CHUNK_INDEX)
        self.assertLess(self.transition.index, 0,
                        "a negative index keeps it out of the published count")
        # It begins AT P0: the first waypoint is one sample into a blend that
        # starts there, so its displacement is the quintic's own s(dt/T).
        s_first, _, _, _ = C.quintic_s(C.CHUNK_SAMPLE_DT_S
                                       / K.TRANSITION_DURATION_S)
        for j in range(6):
            self.assertAlmostEqual(points[0].positions[j],
                                   P0[j] + K.Z4_OFFSET[j] * s_first, 12)
        # It ends EXACTLY at the shifted posture, at rest, twice: the quintic
        # terminal point and the zero-velocity hold the controller requires.
        for point in points[-2:]:
            for j in range(6):
                self.assertAlmostEqual(point.positions[j], self.shifted[j], 12)
            self.assertEqual(list(point.velocities), [0.0] * 6)
        self.assertAlmostEqual(points[-2].time_from_start_s,
                               K.TRANSITION_DURATION_S, 12)
        self.assertAlmostEqual(points[-1].time_from_start_s,
                               K.TRANSITION_DURATION_S + K.TRANSITION_HOLD_S, 12)

    def test_transition_peak_velocity_matches_the_quintic_closed_form(self):
        """1.875*|offset|/T, and BELOW the frozen reference motion's own peak
        commanded velocity, so no new velocity regime is introduced."""
        expected = 1.875 * abs(K.Z4_OFFSET[0]) / K.TRANSITION_DURATION_S
        record = C.assert_plan_within_envelope([self.transition], P0)
        self.assertAlmostEqual(max(record["commanded_abs_vel_max"]), expected, 9)
        reference_peak = max(C.reference_peaks()["peak_abs_vel_rad_s"])
        self.assertLess(expected, reference_peak)
        self.assertLess(expected, D.REFERENCE_VELOCITY_ABORT_RAD_S / 4.0)

    def test_transition_is_geometrically_certified_like_any_candidate(self):
        decision = decide(CAMP.transition_candidate("Z4", self.transition, P0))
        self.assertTrue(decision.accepted, decision.reasons)
        self.assertGreater(decision.clearance.certified_clearance_m,
                           F.CLEARANCE_MARGIN_M)
        self.assertLess(decision.processing_latency_s,
                        F.MAX_FILTER_S_PER_CANDIDATE)

    def test_transition_is_dynamically_feasible_with_wide_margin(self):
        report = D.candidate_velocity_bound(
            CAMP.transition_candidate("Z4", self.transition, P0),
            include_jitter=False)
        verdict = D.feasibility(report)
        self.assertTrue(verdict["feasible"])
        self.assertLess(verdict["utilisation"], 0.25)

    def test_a_transition_outside_the_frozen_envelope_cannot_be_built(self):
        with self.assertRaises(ValueError):
            K.preposition_chunk(P0, (0.0, 0.0, 0.0, 0.0, 0.0, 3.0))

    def test_transition_duration_and_hold_are_declared_constants(self):
        self.assertEqual(K.TRANSITION_DURATION_S, 1.0)
        self.assertEqual(K.TRANSITION_HOLD_S, 0.5)
        self.assertEqual(self.built["transition_duration_s"],
                         K.TRANSITION_DURATION_S)
        self.assertEqual(self.built["transition_hold_s"], K.TRANSITION_HOLD_S)


# --------------------------------------------------------------------------
# The correction must not weaken the experiment
# --------------------------------------------------------------------------

class CorrectedZ4PreservesTheExperimentTests(unittest.TestCase):

    def setUp(self):
        self.frozen = K.build_case("Z4", P0)
        self.corrected = K.build_case("Z4", P0, recovery=True)

    def test_the_six_chunks_and_the_offset_are_bit_for_bit_unchanged(self):
        self.assertEqual(len(self.corrected["plan"]), C.N_CHUNKS)
        for before, after in zip(self.frozen["plan"], self.corrected["plan"]):
            self.assertEqual(before.index, after.index)
            self.assertEqual(before.pos_offset_applied, list(K.Z4_OFFSET))
            self.assertEqual(after.pos_offset_applied, list(K.Z4_OFFSET))
            self.assertEqual(len(before.points), len(after.points))
            for left, right in zip(before.points, after.points):
                self.assertEqual(left.time_from_start_s, right.time_from_start_s)
                self.assertEqual(left.positions, right.positions)
                self.assertEqual(left.velocities, right.velocities)

    def test_zone_and_every_threshold_are_untouched(self):
        self.assertEqual(F.CLEARANCE_MARGIN_M, 0.050)
        self.assertEqual(F.TRACKING_ALLOWANCE_RAD, 0.0100)
        self.assertEqual(F.ADOPTION_JITTER_S, C.MAX_PUBLISH_JITTER_S)
        self.assertEqual(F.MAX_FILTER_S_PER_CANDIDATE, 3.0)
        self.assertEqual(D.REFERENCE_VELOCITY_ABORT_RAD_S, 0.5)
        self.assertEqual(K.Z4_OFFSET, (-0.055, -0.055, -0.055, 0.0, 0.0, 0.0))
        self.assertEqual(F.CS3_ZONE.lower, (0.40, -0.18, 0.54))
        self.assertEqual(F.CS3_ZONE.upper, (0.62, 0.02, 0.76))

    def test_corrected_Z4_is_still_a_near_boundary_acceptance(self):
        certified = [decide(c).clearance.certified_clearance_m
                     for c in self.corrected["candidates"]]
        transition = decide(CAMP.transition_candidate(
            "Z4", self.corrected["transition"], P0))
        worst = min(certified + [transition.clearance.certified_clearance_m])
        self.assertGreater(worst, F.CLEARANCE_MARGIN_M)
        self.assertLess(worst, F.CLEARANCE_MARGIN_M + 0.025,
                        "the corrected Z4 must remain a NEAR-boundary test")
        # Z0 is the same plan with a zero offset. Z4 must still be the
        # tighter of the two by a clear margin, or the offset has stopped
        # doing its job.
        z0 = min(decide(c).clearance.certified_clearance_m
                 for c in K.build_case("Z0", P0, recovery=True)["candidates"])
        self.assertLess(worst, z0 - 0.015)

    def test_corrected_Z4_adoption_seam_matches_Z0s(self):
        """The whole point: after prepositioning, Z4's first seam is the same
        near-zero step Z0's is, because the robot is where the plan thinks."""
        z4 = D.candidate_velocity_bound(self.corrected["candidates"][0],
                                        include_jitter=False)
        z0 = D.candidate_velocity_bound(
            K.build_case("Z0", P0)["candidates"][0], include_jitter=False)
        self.assertLess(z4["adoption_max_step_rad"], 1e-5)
        self.assertAlmostEqual(z4["adoption_max_step_rad"],
                              z0["adoption_max_step_rad"], 12)
        self.assertAlmostEqual(z4["max_abs_vel_rad_s"],
                              z0["max_abs_vel_rad_s"], 12)

    def test_whole_corrected_campaign_is_dynamically_feasible(self):
        offline = CAMP.offline_gate(MODEL, P0, recovery=True)
        self.assertTrue(offline["ok"], offline["failures"])
        self.assertTrue(offline["cases"]["Z4"]["transition"]["accepted"])
        dynamics = CAMP.dynamic_gate(P0, offline, recovery=True)
        self.assertTrue(dynamics["ok"], dynamics["failures"])
        for case in K.EXECUTED_CASES:
            self.assertTrue(dynamics["cases"][case]["feasible"], case)
        self.assertLess(dynamics["worst_utilisation"], 1.0)

    def test_the_replacement_seams_are_checked_across_the_jitter_grid(self):
        """The dynamic gate must cover the same adoption-jitter window the
        geometric filter certifies, not only the nominal instant."""
        dynamics = CAMP.dynamic_gate(
            P0, CAMP.offline_gate(MODEL, P0, recovery=True), recovery=True)
        replacement = [t for t in dynamics["cases"]["Z4"]["trajectories"]
                       if t["index"] >= 1]
        self.assertEqual(len(replacement), C.N_CHUNKS - 1)
        for entry in replacement:
            self.assertEqual(entry["start_states_evaluated"],
                             2 * int(round(F.ADOPTION_JITTER_S
                                           / F.SAMPLE_DT_S)) + 1)

    def test_offline_only_default_mode_is_the_frozen_construction(self):
        self.assertIsNone(K.build_case("Z0", P0)["transition"])
        self.assertIsNone(K.build_case("Z5", P0, recovery=True)["transition"])
        self.assertEqual(
            list(K.build_case("Z4", P0)["candidates"][0].start.positions),
            list(P0))


# --------------------------------------------------------------------------
# Analyzer evidence semantics
# --------------------------------------------------------------------------

def _offline_fixture() -> dict:
    """The frozen campaign's own offline gate shape, reduced to what the
    gate report reads."""
    return dict(
        cases={
            "Z0": dict(expectation="all_accepted", published_chunks=[0],
                       decisions=[dict(accepted=True, candidate=dict(
                           case="Z0", index=0))],
                       max_processing_latency_s=1.0),
            "Z1": dict(expectation="all_rejected", published_chunks=[],
                       decisions=[dict(accepted=False, candidate=dict(
                           case="Z1", index=0))],
                       max_processing_latency_s=1.0),
            "Z2": dict(expectation="all_rejected", published_chunks=[],
                       decisions=[dict(accepted=False, candidate=dict(
                           case="Z2", index=0))],
                       max_processing_latency_s=1.0),
            "Z3": dict(expectation="all_rejected", published_chunks=[],
                       decisions=[dict(accepted=False, candidate=dict(
                           case="Z3", index=0))],
                       max_processing_latency_s=1.0),
            "Z4": dict(expectation="all_accepted", published_chunks=[0],
                       decisions=[dict(accepted=True, candidate=dict(
                           case="Z4", index=0))],
                       max_processing_latency_s=1.0),
            "Z5": dict(expectation="first_accepted_rest_rejected",
                       published_chunks=[0], rejection_time_s=1.0,
                       decisions=[dict(accepted=True, candidate=dict(
                           case="Z5_safe_chunk0", index=0))],
                       max_processing_latency_s=1.0,
                       fallback=dict(kind="active_trajectory_tail",
                                     validated=True,
                                     trajectory=[dict(time_from_start_s=1.0,
                                                      positions=[0.0] * 6,
                                                      velocities=[0.0] * 6)])),
        })


def _manifest(reps: int = 3) -> dict:
    return dict(reps=reps, executed_cases=list(K.EXECUTED_CASES),
                declared_runs=[f"{case}_rep{rep}"
                               for rep in range(1, reps + 1)
                               for case in K.EXECUTED_CASES])


class EvidenceSemanticsTests(unittest.TestCase):

    def test_an_empty_campaign_passes_no_live_gate(self):
        """The vacuity failure: `all(... for run in [])` is True. No gate
        whose provenance includes `live` may PASS with zero runs."""
        report = A.gate_report([], _offline_fixture(), {}, None, _manifest())
        self.assertEqual(report["verdict"], "FAIL")
        for name, provenance in A.GATE_PROVENANCE.items():
            if "live" in provenance:
                self.assertFalse(report["gates"][name],
                                 f"{name} passed with no live evidence")
                self.assertTrue(
                    report["gate_detail"][name]["blocked_by_incomplete_campaign"])

    def test_incomplete_campaign_is_reported_as_incomplete(self):
        whole = A.completeness([], _manifest())
        self.assertFalse(whole["complete"])
        self.assertEqual(whole["declared_run_count"], 9)
        self.assertEqual(whole["executed_run_count"], 0)
        self.assertEqual(len(whole["not_executed"]), 9)
        self.assertIn("Z5_rep3", whole["not_executed"])

    def test_two_of_nine_runs_cannot_qualify_anything_live(self):
        runs = [_run("Z0", 1), _run("Z4", 1, aborted=True)]
        report = A.gate_report(runs, _offline_fixture(), {}, None, _manifest())
        self.assertFalse(report["completeness"]["complete"])
        self.assertEqual(report["completeness"]["executed_run_count"], 2)
        self.assertEqual(len(report["completeness"]["not_executed"]), 7)
        self.assertFalse(report["gates"]["no_measured_zone_penetration"])
        self.assertFalse(report["gates"]["every_run_valid"])
        self.assertEqual(report["verdict"], "FAIL")

    def test_fallback_claim_is_split_into_three_separable_gates(self):
        """The frozen gate reported PASS from offline evidence while Z5 had
        never executed. Offline validation must no longer imply either live
        withholding or measured rest."""
        self.assertIn("fallback_validated_and_reached_rest", A.RETIRED_GATES)
        self.assertEqual(
            A.RETIRED_GATES["fallback_validated_and_reached_rest"],
            ("fallback_offline_validated",
             "fallback_live_withheld_and_continued",
             "fallback_reached_measured_rest"))
        report = A.gate_report([_run("Z0", 1), _run("Z4", 1)],
                               _offline_fixture(), {}, None, _manifest())
        self.assertTrue(report["gates"]["fallback_offline_validated"])
        self.assertFalse(report["gates"]["fallback_live_withheld_and_continued"])
        self.assertFalse(report["gates"]["fallback_reached_measured_rest"])
        self.assertEqual(
            A.GATE_PROVENANCE["fallback_offline_validated"], ("offline",))
        self.assertIn("measured",
                      A.GATE_PROVENANCE["fallback_reached_measured_rest"])

    def test_measured_rest_is_measured_not_commanded(self):
        moving = A.measured_rest_check(dict(
            t=[0.0, 1.0, 2.0],
            vel=[[0.0] * 6, [0.0] * 6, [0.2] + [0.0] * 5]))
        self.assertTrue(moving["checked"])
        self.assertFalse(moving["at_rest"])
        resting = A.measured_rest_check(dict(
            t=[0.0, 1.0, 2.0], vel=[[0.0] * 6] * 3))
        self.assertTrue(resting["at_rest"])
        self.assertEqual(resting["tolerance_rad_s"], C.SETTLE_VEL_TOL_RAD_S)
        absent = A.measured_rest_check(dict(t=[], vel=[]))
        self.assertFalse(absent["checked"])
        self.assertFalse(absent["at_rest"])

    def test_complete_clean_campaign_can_pass_every_gate(self):
        """The strict evidence rule must still be satisfiable, or it would be
        a gate nothing can pass."""
        runs = [_run(case, rep) for rep in (1, 2, 3)
                for case in K.EXECUTED_CASES]
        offline = _offline_fixture()
        offline["cases"]["Z4"]["transition"] = dict(
            accepted=True, clearance=dict(certified_clearance_m=0.068051))
        dynamics = dict(ok=True, cases={case: dict(feasible=True)
                                        for case in K.EXECUTED_CASES})
        regression = dict(executed=True, passed=True,
                          summary=("244", "0", "0", "0"))
        report = A.gate_report(runs, offline, regression, dynamics, _manifest())
        failed = [name for name, value in report["gates"].items() if not value]
        self.assertEqual(failed, [], f"unsatisfiable gates: {failed}")
        self.assertEqual(report["verdict"], "PASS")

    def test_not_run_regression_is_distinguished_from_a_failure(self):
        absent = A.regression_state({})
        self.assertEqual(absent["state"], "not_run")
        self.assertFalse(absent["evidence_present"])
        self.assertIn("absence of evidence", absent["note"])

        skipped = A.regression_state(dict(executed=False, passed=False,
                                          skipped_reason="teardown unclean"))
        self.assertEqual(skipped["state"], "not_run")
        self.assertFalse(skipped["evidence_present"])

        failed = A.regression_state(dict(executed=True, passed=False,
                                         summary=("244", "1", "0", "0")))
        self.assertEqual(failed["state"], "failed")
        self.assertTrue(failed["evidence_present"])

        passed = A.regression_state(dict(executed=True, passed=True,
                                         summary=("244", "0", "0", "0")))
        self.assertEqual(passed["state"], "passed")
        self.assertTrue(passed["evidence_present"])
        self.assertNotEqual(absent["state"], failed["state"])

    def test_offline_derived_gates_declare_their_provenance(self):
        for name in ("unsafe_candidates_all_rejected",
                     "fallback_offline_validated",
                     "filter_latency_within_declared_bound",
                     "dynamic_feasibility_predicted",
                     "prepositioning_transition_certified"):
            self.assertEqual(A.GATE_PROVENANCE[name], ("offline",), name)
        self.assertEqual(A.GATE_PROVENANCE["production_regression_244"],
                         ("regression",))

    def test_missing_dynamic_record_is_absence_not_pass(self):
        runs = [_run(case, rep) for rep in (1, 2, 3)
                for case in K.EXECUTED_CASES]
        report = A.gate_report(runs, _offline_fixture(),
                               dict(executed=True, passed=True), None,
                               _manifest())
        self.assertFalse(report["gates"]["dynamic_feasibility_predicted"])
        self.assertFalse(report["gates"]["prepositioning_transition_certified"])


def _run(case: str, rep: int, *, aborted: bool = False) -> dict:
    """A synthetic analysed run with every live gate satisfied, so a test can
    break exactly one thing at a time."""
    return dict(
        case=case, repetition=rep, aborted=aborted,
        invalid_reasons=["aborted"] if aborted else [],
        zone_penetration_samples=0,
        predicted_min_certified_clearance_m=0.06,
        measured_min_clearance_m=0.09,
        tracking_assumption=dict(assumption_checked=True, assumption_valid=True),
        clearance_bound_assumption_valid=True,
        adoption_jitter_within_evaluated_window=True,
        published_chunk_count=1, chunks_seen_on_wire=1,
        initial_reset_observed=True,
        preposition=None if case != "Z4" else dict(settle=dict(settled=True)),
        preposition_settled=None if case != "Z4" else True,
        measured_rest=dict(checked=True, at_rest=True),
        live_reference_velocity=dict(checked=True, within_abort_threshold=True,
                                     limit_rad_s=0.5),
    )


# --------------------------------------------------------------------------
# The recovery contract must gate the campaign
# --------------------------------------------------------------------------

class RecoveryContractGuardTests(unittest.TestCase):

    CONTRACT = C.REPO / "docs/chunk_safety/CS3R_RECOVERY_CONTRACT.md"

    def test_the_recovery_contract_exists_and_retains_the_frozen_quantities(self):
        self.assertTrue(self.CONTRACT.is_file(),
                        "the CS3R recovery contract must exist")
        text = self.CONTRACT.read_text()
        for required in ("0.050 m", "0.010 rad", "0.5 rad/s", "0.055 rad",
                         "nine", "CS3_ZONE_A", "51-state",
                         "CS03_ZONES_CONTRACT.md"):
            self.assertIn(required, text, f"the contract must retain {required}")

    def test_a_draft_recovery_contract_blocks_the_recovery_campaign(self):
        banner = "\n".join(self.CONTRACT.read_text().splitlines()[:6])
        if "**Status: FROZEN" in banner and "NOT FROZEN" not in banner:
            self.skipTest("manual freeze completed; draft refusal is "
                          "inapplicable")
        script = pathlib.Path(__file__).with_name("cs3_campaign.py")
        with tempfile.TemporaryDirectory() as tmp:
            evidence = pathlib.Path(tmp) / "must_not_exist"
            proc = subprocess.run(
                [sys.executable, str(script), "--recovery",
                 "--evidence", str(evidence)],
                capture_output=True, text=True, timeout=180)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertFalse(evidence.exists())

    def test_offline_only_never_needs_a_freeze_and_launches_nothing(self):
        script = pathlib.Path(__file__).with_name("cs3_campaign.py")
        with tempfile.TemporaryDirectory() as tmp:
            evidence = pathlib.Path(tmp) / "offline"
            proc = subprocess.run(
                [sys.executable, str(script), "--recovery", "--offline-only",
                 "--evidence", str(evidence)],
                capture_output=True, text=True, timeout=1800)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            report = json.loads((evidence / "cs3_offline_gate.json").read_text())
            self.assertTrue(report["ok"], report["failures"])
            self.assertTrue(report["recovery"])
            dynamics = json.loads(
                (evidence / "cs3_dynamic_gate.json").read_text())
            self.assertTrue(dynamics["ok"], dynamics["failures"])
            self.assertEqual(dynamics["limit_rad_s"],
                             D.REFERENCE_VELOCITY_ABORT_RAD_S)


if __name__ == "__main__":
    unittest.main(verbosity=2)
