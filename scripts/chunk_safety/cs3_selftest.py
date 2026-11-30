#!/usr/bin/env python3
"""CS3 offline regression for the virtual safety-zone filter.

NAMING. **CS3** (virtual keep-out zones), not the historical **CS0.3**
(`cs03_*`). Run before any CS3 live campaign:

    cd scripts/chunk_safety && python3 cs3_selftest.py

No simulator, no publication, no ROS node. `PyKDL` is imported ONLY here, as
an independent kinematics engine to cross-check the filter's own forward
kinematics; the filter itself does not depend on it.
"""

from __future__ import annotations

import math
import pathlib
import subprocess
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cs03_common as C
import cs3_cases as K
import cs3_filter as F
import cs3_geometry as G

MODEL = G.load_model()
P0 = C.load_p0()
ZONE = F.CS3_ZONE
GRIPPER_LINKS = ("ur_to_robotiq_link", "gripper_base_link", "jaw_fixed_link",
                 "pad_fixed_link", "jaw_moving_link", "pad_moving_link")
ARM_LINKS = ("upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link",
             "wrist_3_link")


def decide(candidate) -> F.Decision:
    return F.evaluate(candidate, ZONE, MODEL, P0)


# --------------------------------------------------------------------------
# Geometry: the enclosures must over-approximate, never under-approximate
# --------------------------------------------------------------------------

class ConservativeGeometryTests(unittest.TestCase):

    def test_every_capsule_encloses_its_own_link_geometry(self):
        env = MODEL.env
        for name in G.MODELLED_LINKS:
            capsule = MODEL.capsules[name]
            vertices, source = G.link_vertices(
                MODEL.links[name], env,
                allow_visual_fallback=name in G.GEOMETRY_SOURCE_FALLBACK)
            self.assertEqual(source, capsule.source, name)
            a, b = capsule.endpoints()
            if name in MODEL._subtree_links(
                    MODEL.joints[G.SWEPT_PRISMATIC_JOINT].child):
                # Swept enclosure: check the whole declared prismatic travel.
                joint = MODEL.joints[G.SWEPT_PRISMATIC_JOINT]
                axis = joint.axis / np.linalg.norm(joint.axis)
                travel = abs((joint.upper or 0.0) - (joint.lower or 0.0))
                checked = np.vstack([vertices + axis * travel * fraction
                                     for fraction in np.linspace(0.0, 1.0, 9)])
            else:
                checked = vertices
            worst = float(np.max(G.point_segment_distance(checked, a, b)))
            self.assertLessEqual(worst, capsule.radius + 1e-9,
                                 f"{name}: capsule does not enclose its geometry")

    def test_capsule_fit_rejects_nonfinite_and_empty_geometry(self):
        with self.assertRaises(ValueError):
            G.fit_capsule("bad", np.zeros((0, 3)), "collision")
        with self.assertRaises(ValueError):
            G.fit_capsule("bad", np.array([[0.0, 0.0, math.nan]]), "collision")

    def test_capsule_fit_is_deterministic(self):
        vertices = np.array([[0.1, 0.0, 0.0], [-0.1, 0.0, 0.0],
                             [0.0, 0.02, 0.01], [0.0, -0.02, -0.01]])
        first = G.fit_capsule("probe", vertices, "collision")
        second = G.fit_capsule("probe", vertices.copy(), "collision")
        self.assertEqual(first, second)

    def test_exact_segment_box_distance_matches_dense_sampling(self):
        rng = np.random.default_rng(11)
        worst = 0.0
        for _ in range(500):
            a = rng.uniform(-1.0, 1.0, 3)
            b = rng.uniform(-1.0, 1.0, 3)
            lower = rng.uniform(-0.6, 0.2, 3)
            upper = lower + rng.uniform(0.05, 0.8, 3)
            exact, witness = G.segment_box_distance(a, b, lower, upper)
            grid = np.linspace(0.0, 1.0, 20001).reshape(-1, 1)
            dense = float(np.min(G.point_box_distance(a + grid * (b - a),
                                                      lower, upper)))
            self.assertLessEqual(exact, dense + 1e-9)
            worst = max(worst, dense - exact)
            self.assertAlmostEqual(
                exact, float(G.point_box_distance(witness, lower, upper)[0]),
                places=12)
        self.assertLess(worst, 1e-5, "dense sampling disagrees beyond its own "
                                     "grid resolution")

    def test_motion_bound_dominates_measured_displacement(self):
        """The Lipschitz bound must never under-estimate real motion."""
        rng = np.random.default_rng(5)
        for _ in range(60):
            q0 = np.asarray(P0) + rng.uniform(-1.0, 1.0, 6)
            q1 = q0 + rng.uniform(-0.05, 0.05, 6)
            bound = MODEL.motion_bound_m(q0, q1)
            before = MODEL.capsules_in_base(q0)
            after = MODEL.capsules_in_base(q1)
            moved = max(max(float(np.linalg.norm(x[1] - y[1])),
                            float(np.linalg.norm(x[2] - y[2])))
                        for x, y in zip(before, after))
            self.assertLessEqual(moved, bound + 1e-12)

    def test_net_endpoint_displacement_alone_is_not_a_valid_interval_bound(self):
        """A joint can reverse INSIDE a sampling interval.

        Endpoint positions equal and endpoint velocities +2.0 / -2.0 rad/s
        over 2 ms: net displacement is zero, so the pure joint-displacement
        map reports 0, while the enclosures genuinely move. This is the gap
        `interval_motion_bound` exists to close, pinned here so the weaker
        bound can never be reinstated unnoticed.
        """
        from scipy.interpolate import CubicHermiteSpline
        h = 0.002
        q0 = np.zeros(6)
        q1 = np.zeros(6)
        v0 = np.array([2.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        v1 = -v0
        self.assertEqual(MODEL.motion_bound_m(q0, q1), 0.0)
        spline = CubicHermiteSpline([0.0, h], np.stack((q0, q1)),
                                    np.stack((v0, v1)), axis=0)
        reference = MODEL.capsules_in_base(q0)
        excursion = 0.0
        for t in np.linspace(0.0, h, 201):
            placed = MODEL.capsules_in_base(np.asarray(spline(float(t))))
            excursion = max(excursion,
                            max(max(float(np.linalg.norm(x[1] - y[1])),
                                    float(np.linalg.norm(x[2] - y[2])))
                                for x, y in zip(reference, placed)))
        self.assertGreater(excursion, 1e-4,
                           "the reversal must actually move the enclosures")
        self.assertLessEqual(
            excursion, F.interval_motion_bound(MODEL, q0, q1, v0, v1, h),
            "interval_motion_bound must cover an in-interval reversal")

    def test_interval_bound_dominates_randomised_cubic_interpolants(self):
        """Property check over random Hermite segments, including coarse
        intervals and sign-reversing endpoint velocities, where interior
        extrema are large enough to matter."""
        from scipy.interpolate import CubicHermiteSpline
        rng = np.random.default_rng(23)
        for _ in range(120):
            h = float(rng.uniform(0.002, 0.050))
            q0 = np.asarray(P0) + rng.uniform(-0.8, 0.8, 6)
            v0 = rng.uniform(-2.0, 2.0, 6)
            v1 = rng.uniform(-2.0, 2.0, 6)
            q1 = q0 + rng.uniform(-0.05, 0.05, 6)
            spline = CubicHermiteSpline([0.0, h], np.stack((q0, q1)),
                                        np.stack((v0, v1)), axis=0)
            bound = F.interval_motion_bound(MODEL, q0, q1, v0, v1, h)
            reference = MODEL.capsules_in_base(q0)
            for t in np.linspace(0.0, h, 41):
                placed = MODEL.capsules_in_base(np.asarray(spline(float(t))))
                moved = max(max(float(np.linalg.norm(x[1] - y[1])),
                                float(np.linalg.norm(x[2] - y[2])))
                            for x, y in zip(reference, placed))
                self.assertLessEqual(moved, bound + 1e-12)

    def test_interval_bound_rejects_malformed_arguments(self):
        q = np.asarray(P0)
        v = np.zeros(6)
        for bad in (0.0, -1.0, math.nan, math.inf):
            with self.subTest(h=bad):
                with self.assertRaises(ValueError):
                    F.interval_motion_bound(MODEL, q, q, v, v, bad)
        with self.assertRaises(ValueError):
            F.interval_motion_bound(MODEL, q, q, v, np.full(6, math.nan), 0.002)
        with self.assertRaises(ValueError):
            F.interval_motion_bound(MODEL, q, q[:4], v, v, 0.002)

    def test_certified_clearance_uses_the_velocity_aware_bound(self):
        """The recorded worst interval bound must exceed what the pure
        displacement map would have reported for the same interval."""
        candidate = K.build_case("Z0", P0)["candidates"][1]
        times, samples, speeds = F.interpolate_candidate(candidate,
                                                         candidate.start)
        richer = poorer = 0.0
        for index in range(len(times) - 1):
            h = float(times[index + 1] - times[index])
            richer = max(richer, F.interval_motion_bound(
                MODEL, samples[index], samples[index + 1],
                speeds[index], speeds[index + 1], h))
            poorer = max(poorer, MODEL.motion_bound_m(samples[index],
                                                      samples[index + 1]))
        self.assertGreater(richer, poorer)
        self.assertGreater(
            F.path_clearance(MODEL, times, samples, speeds, ZONE)
            .worst_motion_bound_m, 0.0)

    def test_zone_rejects_malformed_geometry_and_foreign_frames(self):
        with self.assertRaises(ValueError):
            G.KeepOutZone("bad", (0.1, 0.1, 0.1), (0.1, 0.2, 0.3))
        with self.assertRaises(ValueError):
            G.KeepOutZone("bad", (0.0, 0.0, 0.0), (math.inf, 0.1, 0.1))
        with self.assertRaises(ValueError):
            G.KeepOutZone("bad", (0.0, 0.0, 0.0), (0.1, 0.1, 0.1), frame="world")


# --------------------------------------------------------------------------
# Coordinate-frame correctness
# --------------------------------------------------------------------------

def _kdl_chain(target: str):
    import PyKDL as kdl
    sequence, link = [], target
    while link != G.BASE_FRAME:
        joint = next(j for j in MODEL.joints.values() if j.child == link)
        sequence.append(joint)
        link = joint.parent
    chain, names = kdl.Chain(), []
    for joint in reversed(sequence):
        rotation = joint.origin[:3, :3]
        translation = joint.origin[:3, 3]
        frame = kdl.Frame(kdl.Rotation(*rotation.flatten().tolist()),
                          kdl.Vector(*translation.tolist()))
        if joint.kind == "fixed":
            kdl_joint = kdl.Joint(joint.name, kdl.Joint.Fixed)
        else:
            # URDF composes origin THEN motion; KDL composes joint THEN tip.
            # The equivalent KDL joint acts about the line through origin.p
            # along origin.M * axis.
            axis = rotation @ (joint.axis / np.linalg.norm(joint.axis))
            kind = (kdl.Joint.RotAxis if joint.kind in ("revolute", "continuous")
                    else kdl.Joint.TransAxis)
            kdl_joint = kdl.Joint(joint.name, kdl.Vector(*translation.tolist()),
                                  kdl.Vector(*axis.tolist()), kind)
            names.append(joint.name)
        chain.addSegment(kdl.Segment(joint.child, kdl_joint, frame))
    return chain, names


class CoordinateFrameTests(unittest.TestCase):

    def test_forward_kinematics_matches_an_independent_engine(self):
        """Cross-check every modelled link against PyKDL, not against itself."""
        import PyKDL as kdl
        rng = np.random.default_rng(3)
        configurations = [np.asarray(P0) + rng.uniform(-1.2, 1.2, 6)
                          for _ in range(25)]
        for target in G.MODELLED_LINKS:
            chain, names = _kdl_chain(target)
            solver = kdl.ChainFkSolverPos_recursive(chain)
            for q in configurations:
                values = dict(zip(C.ARM_JOINTS, q))
                values[G.SWEPT_PRISMATIC_JOINT] = 0.0
                array = kdl.JntArray(chain.getNrOfJoints())
                for index, name in enumerate(names):
                    array[index] = values[name]
                frame = kdl.Frame()
                solver.JntToCart(array, frame)
                mine = MODEL.link_transforms(q)[target]
                self.assertLess(
                    float(np.max(np.abs(
                        np.array([frame.p[0], frame.p[1], frame.p[2]])
                        - mine[:3, 3]))), 1e-12, target)
                reference = np.array([[frame.M[r, c] for c in range(3)]
                                      for r in range(3)])
                self.assertLess(float(np.max(np.abs(reference - mine[:3, :3]))),
                                1e-12, target)

    def test_transforms_are_proper_rigid_motions(self):
        for q in (P0, [v + 0.7 for v in P0]):
            for name, T in MODEL.link_transforms(q).items():
                R = T[:3, :3]
                self.assertLess(float(np.max(np.abs(R @ R.T - np.eye(3)))),
                                1e-12, name)
                self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=12,
                                       msg=name)
                self.assertEqual(T[3].tolist(), [0.0, 0.0, 0.0, 1.0])

    def test_zone_is_read_in_the_base_frame_not_the_world_frame(self):
        """Translating the zone equals translating the robot the other way.

        A frame mix-up would break this identity, and the second assertion
        pins the declared zone to a height well above the table: the robot
        base sits at world z = 0.75 (config/scene.yaml robot.base_pose.z), so
        the zone spans world z 1.29 .. 1.51 m.
        """
        self.assertEqual(ZONE.frame, G.BASE_FRAME)
        shift = np.array([0.03, -0.02, 0.05])
        moved = G.KeepOutZone("shifted", tuple(np.asarray(ZONE.lower) + shift),
                              tuple(np.asarray(ZONE.upper) + shift))
        for link, a, b, radius in MODEL.capsules_in_base(P0):
            direct = G.segment_box_distance(a, b, *moved.bounds())[0]
            equivalent = G.segment_box_distance(a - shift, b - shift,
                                                *ZONE.bounds())[0]
            self.assertAlmostEqual(direct, equivalent, places=12, msg=link)
        base_z = 0.75
        self.assertAlmostEqual(ZONE.lower[2] + base_z, 1.29, places=9)
        self.assertAlmostEqual(ZONE.upper[2] + base_z, 1.51, places=9)
        self.assertGreater(ZONE.lower[2] + base_z, C.TABLE_SURFACE_Z_M)


# --------------------------------------------------------------------------
# Accept / reject behaviour on the predeclared cases
# --------------------------------------------------------------------------

class CaseDecisionTests(unittest.TestCase):

    def test_Z0_nominal_is_accepted_on_every_chunk(self):
        built = K.build_case("Z0", P0)
        self.assertEqual(len(built["candidates"]), C.N_CHUNKS)
        for candidate in built["candidates"]:
            decision = decide(candidate)
            self.assertTrue(decision.accepted,
                            f"Z0 chunk {candidate.index}: {decision.reasons}")
            self.assertGreater(decision.clearance.certified_clearance_m,
                               F.CLEARANCE_MARGIN_M)

    def test_Z4_near_boundary_is_accepted_and_is_actually_near(self):
        built = K.build_case("Z4", P0)
        certified = []
        for candidate in built["candidates"]:
            decision = decide(candidate)
            self.assertTrue(decision.accepted,
                            f"Z4 chunk {candidate.index}: {decision.reasons}")
            certified.append(decision.clearance.certified_clearance_m)
        worst = min(certified)
        self.assertGreater(worst, F.CLEARANCE_MARGIN_M)
        self.assertLess(worst, F.CLEARANCE_MARGIN_M + 0.025,
                        "Z4 is supposed to be a NEAR-boundary acceptance")

    def test_Z4_stays_inside_the_unchanged_cs03_publication_envelope(self):
        """The CS0.3 guard is not touched, so an executed Z4 must satisfy it."""
        built = K.build_case("Z4", P0)
        record = C.assert_plan_within_envelope(built["plan"], P0)
        for index, (low, _) in enumerate(record["frozen_bounds"]):
            self.assertGreater(record["commanded_min"][index], low)

    def test_Z1_target_inside_the_zone_is_rejected(self):
        built = K.build_case("Z1", P0)
        decision = decide(built["candidates"][0])
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reasons, [F.REASON_ZONE])
        self.assertLess(decision.clearance.min_sampled_clearance_m, 0.0)
        self.assertGreater(decision.clearance.sampled_penetration_depth_m, 0.0)
        target = built["candidates"][0].waypoints[-1].positions
        self.assertLess(
            G.configuration_clearance(MODEL, target, ZONE).clearance_m, 0.0,
            "Z1's own target waypoint must be inside the zone")

    def test_Z2_between_waypoint_crossing_is_detected(self):
        """Every waypoint AND the start state clear the zone by more than the
        margin, yet the interpolated path does not. This is the case that
        proves waypoint-only and endpoint-only checking are insufficient."""
        candidate = K.build_case("Z2", P0)["candidates"][0]
        start = G.configuration_clearance(MODEL, candidate.start.positions,
                                          ZONE).clearance_m
        self.assertGreater(start, F.CLEARANCE_MARGIN_M)
        for order, point in enumerate(candidate.waypoints):
            self.assertGreater(
                G.configuration_clearance(MODEL, point.positions, ZONE).clearance_m,
                F.CLEARANCE_MARGIN_M, f"Z2 waypoint {order} should be clear")
        decision = decide(candidate)
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reasons, [F.REASON_ZONE])
        self.assertLess(decision.clearance.min_sampled_clearance_m, 0.0)
        self.assertGreater(decision.clearance.worst_time_s, 0.0)
        self.assertLess(decision.clearance.worst_time_s,
                        candidate.waypoints[-1].time_from_start_s)

    def test_Z3_link_violation_is_detected_independently_of_the_tcp(self):
        candidate = K.build_case("Z3", P0)["candidates"][0]
        decision = decide(candidate)
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reasons, [F.REASON_ZONE])
        self.assertIn(decision.clearance.worst_link, ARM_LINKS)
        per_link = decision.clearance.per_link_min_m
        for link in GRIPPER_LINKS:
            self.assertGreater(per_link[link], F.CLEARANCE_MARGIN_M,
                               f"Z3 must keep {link} clear of the zone")
        self.assertLess(min(per_link[link] for link in ARM_LINKS), 0.0)

    def test_a_tcp_only_check_would_have_accepted_Z3(self):
        """Direct evidence that TCP-only checking is insufficient."""
        candidate = K.build_case("Z3", P0)["candidates"][0]
        _, samples, _ = F.interpolate_candidate(candidate, candidate.start)
        worst_pads = min(
            min(G.configuration_clearance(MODEL, row, ZONE).per_link_m[link]
                for link in ("pad_fixed_link", "pad_moving_link"))
            for row in samples[::10])
        self.assertGreater(worst_pads, F.CLEARANCE_MARGIN_M)
        self.assertFalse(decide(candidate).accepted)

    def _slab_at_clearance(self, target_clearance_m: float):
        """A box placed so `forearm_link`'s clearance at P0 is EXACTLY the
        target, with the geometry arranged so the arithmetic is exact.

        Growing a box uniformly does not reduce a distance by the growth when
        the closest feature is an edge or corner, so the zone is instead
        placed as a slab whose nearest feature is one +x face, spanning y and
        z widely enough to straddle the capsule. The segment-to-box distance
        is then purely along x, and clearance is the declared target by
        construction -- which the test verifies rather than assumes.
        """
        placed = {item[0]: item for item in MODEL.capsules_in_base(P0)}
        _, a, b, radius = placed["forearm_link"]
        face_x = max(float(a[0]), float(b[0])) + radius + target_clearance_m
        slab = G.KeepOutZone("slab", (face_x, -0.60, 0.20),
                             (face_x + 0.30, 0.90, 1.00))
        measured = G.configuration_clearance(MODEL, P0, slab)
        self.assertAlmostEqual(measured.per_link_m["forearm_link"],
                               target_clearance_m, places=9)
        return slab, measured

    def test_a_link_exactly_on_a_zone_face_has_zero_clearance(self):
        """Touching is clearance zero, which does not EXCEED the margin."""
        slab, measured = self._slab_at_clearance(0.0)
        self.assertEqual(measured.link, "forearm_link")
        self.assertAlmostEqual(measured.clearance_m, 0.0, places=9)
        candidate = F.Candidate("boundary", 0, F.StartState.at_rest(P0),
                                [C.ChunkPoint(1.0, list(P0), [0.0] * 6)])
        decision = F.evaluate(candidate, slab, MODEL, P0)
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reasons, [F.REASON_ZONE])

    def test_just_inside_the_margin_is_rejected_and_just_outside_accepted(self):
        """The accept/reject boundary sits exactly at the declared margin."""
        candidate = F.Candidate("boundary", 0, F.StartState.at_rest(P0),
                                [C.ChunkPoint(1.0, list(P0), [0.0] * 6)])
        inside, measured = self._slab_at_clearance(F.CLEARANCE_MARGIN_M - 0.002)
        self.assertEqual(measured.link, "forearm_link")
        self.assertLess(measured.clearance_m, F.CLEARANCE_MARGIN_M)
        decision = F.evaluate(candidate, inside, MODEL, P0)
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reasons, [F.REASON_ZONE])

        outside, measured = self._slab_at_clearance(F.CLEARANCE_MARGIN_M + 0.004)
        self.assertGreater(measured.clearance_m, F.CLEARANCE_MARGIN_M)
        self.assertTrue(F.evaluate(candidate, outside, MODEL, P0).accepted)


# --------------------------------------------------------------------------
# Malformed and nonfinite input
# --------------------------------------------------------------------------

class MalformedInputTests(unittest.TestCase):

    def _candidate(self, waypoints, start=None):
        return F.Candidate("malformed", 0, start or F.StartState.at_rest(P0),
                           waypoints)

    def test_nonfinite_positions_velocities_and_times_are_rejected(self):
        for bad in (math.nan, math.inf, -math.inf):
            with self.subTest(value=bad):
                positions = list(P0)
                positions[2] = bad
                decision = decide(self._candidate(
                    [C.ChunkPoint(1.0, positions, [0.0] * 6)]))
                self.assertFalse(decision.accepted)
                self.assertIn(F.REASON_NONFINITE, decision.reasons)
                self.assertIsNone(decision.clearance)
                velocities = [0.0] * 6
                velocities[0] = bad
                decision = decide(self._candidate(
                    [C.ChunkPoint(0.5, list(P0), velocities),
                     C.ChunkPoint(1.0, list(P0), [0.0] * 6)]))
                self.assertFalse(decision.accepted)
                self.assertIn(F.REASON_NONFINITE, decision.reasons)
                decision = decide(self._candidate(
                    [C.ChunkPoint(bad, list(P0), [0.0] * 6)]))
                self.assertFalse(decision.accepted)
                self.assertIn(F.REASON_NONFINITE, decision.reasons)

    def test_nonfinite_start_state_is_rejected(self):
        start = F.StartState(tuple([math.nan] + list(P0[1:])), (0.0,) * 6)
        decision = decide(self._candidate(
            [C.ChunkPoint(1.0, list(P0), [0.0] * 6)], start))
        self.assertFalse(decision.accepted)
        self.assertIn(F.REASON_NONFINITE, decision.reasons)

    def test_structurally_malformed_candidates_are_rejected(self):
        cases = {
            "empty": [],
            "short_positions": [C.ChunkPoint(1.0, list(P0[:4]), [0.0] * 6)],
            "short_velocities": [C.ChunkPoint(1.0, list(P0), [0.0] * 3)],
            "zero_time": [C.ChunkPoint(0.0, list(P0), [0.0] * 6)],
            "negative_time": [C.ChunkPoint(-1.0, list(P0), [0.0] * 6)],
            "non_monotonic": [C.ChunkPoint(1.0, list(P0), [0.1] * 6),
                              C.ChunkPoint(0.5, list(P0), [0.0] * 6)],
            "nonzero_terminal_velocity": [C.ChunkPoint(1.0, list(P0), [0.1] * 6)],
        }
        for label, waypoints in cases.items():
            with self.subTest(case=label):
                decision = decide(self._candidate(waypoints))
                self.assertFalse(decision.accepted)
                self.assertIn(F.REASON_MALFORMED, decision.reasons)
                self.assertIsNone(decision.clearance)

    def test_out_of_domain_candidate_is_rejected_with_its_own_reason(self):
        far = [v + 2.5 for v in P0]
        decision = decide(self._candidate(
            [C.ChunkPoint(2.0, far, [0.0] * 6)]))
        self.assertFalse(decision.accepted)
        self.assertIn(F.REASON_ENVELOPE, decision.reasons)
        self.assertNotIn(F.REASON_ZONE, decision.reasons)

    def test_unsafe_cases_are_rejected_on_the_zone_not_on_the_envelope(self):
        for case in ("Z1", "Z2", "Z3"):
            with self.subTest(case=case):
                decision = decide(K.build_case(case, P0)["candidates"][0])
                self.assertEqual(decision.reasons, [F.REASON_ZONE])


# --------------------------------------------------------------------------
# Fallback
# --------------------------------------------------------------------------

class FallbackTests(unittest.TestCase):

    def test_Z5_rejects_the_replacement_and_validates_the_held_tail(self):
        built = K.build_case("Z5", P0)
        safe, unsafe = built["candidates"]
        self.assertTrue(decide(safe).accepted)
        rejection = decide(unsafe)
        self.assertFalse(rejection.accepted)
        self.assertEqual(rejection.reasons, [F.REASON_ZONE])
        fallback = F.select_fallback("Z5", built["active"],
                                    built["rejection_time_s"], ZONE, MODEL, P0)
        self.assertTrue(fallback.validated)
        self.assertEqual(fallback.kind, F.FALLBACK_ACTIVE_TAIL)
        self.assertGreater(fallback.clearance.certified_clearance_m,
                           F.CLEARANCE_MARGIN_M)
        self.assertTrue(all(abs(v) <= 1e-12
                            for v in fallback.trajectory[-1].velocities),
                        "a fallback must reach rest")

    def test_bounded_brake_reaches_rest_and_is_validated(self):
        reference = F.reference_state_at(
            F.candidate_from_chunk("probe", K.offset_chunk(0, P0, (0.0,) * 6),
                                   F.StartState.at_rest(P0)), 1.0)
        self.assertGreater(max(abs(v) for v in reference.velocities), 0.0)
        brake = F.bounded_brake_candidate("probe", reference)
        self.assertTrue(all(abs(v) <= 1e-12 for v in brake.waypoints[-1].velocities))
        decision = F.evaluate(brake, ZONE, MODEL, P0)
        self.assertTrue(decision.accepted, decision.reasons)
        self.assertLessEqual(F.peak_abs_acceleration(brake),
                             F.FALLBACK_MAX_ABS_ACC_RAD_S2)

    def test_brake_rejects_a_nonfinite_or_nonpositive_duration(self):
        rest = F.StartState.at_rest(P0)
        for bad in (0.0, -1.0, math.nan, math.inf):
            with self.subTest(duration=bad):
                with self.assertRaises(ValueError):
                    F.bounded_brake_candidate("probe", rest, bad)

    def test_no_validated_fallback_is_reported_rather_than_invented(self):
        """With the zone grown to swallow the held trajectory and the brake,
        selection must return `none_validated` and say execution is prevented."""
        active = F.candidate_from_chunk(
            "swallowed", K.offset_chunk(0, P0, (0.0,) * 6),
            F.StartState.at_rest(P0))
        swallowing = G.KeepOutZone("swallowing", (-2.0, -2.0, -2.0), (2.0, 2.0, 2.0))
        fallback = F.select_fallback("swallowed", active, 1.0, swallowing,
                                     MODEL, P0)
        self.assertFalse(fallback.validated)
        self.assertEqual(fallback.kind, F.FALLBACK_NONE)
        self.assertEqual(fallback.trajectory, [])
        self.assertTrue(any("execution must be prevented" in line
                            for line in fallback.detail), fallback.detail)

    def test_fallback_without_an_active_trajectory_is_not_invented(self):
        fallback = F.select_fallback("none", None, 1.0, ZONE, MODEL, P0)
        self.assertFalse(fallback.validated)
        self.assertEqual(fallback.kind, F.FALLBACK_NONE)

    def test_active_tail_refuses_a_rejection_instant_past_its_end(self):
        active = F.candidate_from_chunk(
            "late", K.offset_chunk(0, P0, (0.0,) * 6), F.StartState.at_rest(P0))
        with self.assertRaises(ValueError):
            F.active_tail_candidate("late", active, 99.0)


# --------------------------------------------------------------------------
# Interpolation model, determinism and declarations
# --------------------------------------------------------------------------

class InterpolationAndDeterminismTests(unittest.TestCase):

    def test_interpolation_covers_the_blend_and_every_segment_without_gaps(self):
        candidate = K.build_case("Z0", P0)["candidates"][0]
        times, samples, speeds = F.interpolate_candidate(candidate,
                                                         candidate.start)
        self.assertEqual(len(times), len(samples))
        self.assertEqual(len(times), len(speeds))
        self.assertAlmostEqual(times[0], 0.0, places=12)
        self.assertAlmostEqual(times[-1],
                               candidate.waypoints[-1].time_from_start_s,
                               places=9)
        self.assertLessEqual(float(np.max(np.diff(times))),
                             F.SAMPLE_DT_S + 1e-12)
        self.assertTrue(np.all(np.diff(times) > 0.0))
        for point in candidate.waypoints:
            index = int(np.argmin(np.abs(times - point.time_from_start_s)))
            self.assertLess(float(np.max(np.abs(samples[index]
                                               - np.asarray(point.positions)))),
                            1e-9)

    def test_sampling_resolution_is_the_declared_controller_period(self):
        self.assertAlmostEqual(F.SAMPLE_DT_S, 1.0 / C.CONTROLLER_UPDATE_RATE_HZ,
                               places=12)
        self.assertAlmostEqual(F.SAMPLE_DT_S, 0.002, places=12)

    def test_adoption_jitter_window_is_evaluated_not_assumed(self):
        built = K.build_case("Z0", P0)
        later = built["candidates"][1]
        self.assertGreater(len(later.start_states()), 1)
        expected = 2 * int(round(F.ADOPTION_JITTER_S / F.SAMPLE_DT_S)) + 1
        self.assertEqual(len(later.start_states()), expected)
        self.assertEqual(decide(later).start_states_evaluated, expected)

    @staticmethod
    def _off_grid_start_state(active, instant_s: float) -> F.StartState:
        """A reference state at an instant strictly BETWEEN grid points.

        `F.reference_state_at` snaps to the nearest sample of its own
        `SAMPLE_DT_S` grid, so it cannot produce an off-grid state and must
        not be used to build one. This resamples the same interpolant eight
        times finer and reads the state there instead.
        """
        fine = F.SAMPLE_DT_S / 8.0
        times, samples, speeds = F.interpolate_candidate(active, active.start,
                                                          fine)
        index = int(np.argmin(np.abs(times - instant_s)))
        return F.StartState(tuple(float(v) for v in samples[index]),
                            tuple(float(v) for v in speeds[index]))

    def test_adoption_grid_is_discrete_and_the_claim_is_restricted_to_it(self):
        """The adoption grid is NOT a continuous-time guarantee.

        Trajectory time IS covered continuously, by the per-interval Lipschitz
        bound. The ADOPTION instant is not: only the declared 2 ms grid over
        +-ADOPTION_JITTER_S is evaluated, and `reference_state_at` snaps to
        that grid, so an adoption instant strictly between two grid points
        yields a start state that was never evaluated. This test pins the
        grid's structure, demonstrates the off-grid state really is absent,
        and records the measured sensitivity so the size of the gap stays
        visible. The sensitivity is a MEASUREMENT, not a bound; the contract
        restricts the claim to the evaluated grid.
        """
        built = K.build_case("Z0", P0)
        active, later = built["candidates"][0], built["candidates"][1]
        states = later.start_states()
        self.assertEqual(len(states),
                         2 * int(round(F.ADOPTION_JITTER_S / F.SAMPLE_DT_S)) + 1)

        off_grid = self._off_grid_start_state(
            active, C.CHUNK_PERIOD_S + F.SAMPLE_DT_S / 2.0)
        self.assertFalse(
            any(max(abs(a - b) for a, b in zip(off_grid.positions,
                                               state.positions)) < 1e-12
                for state in states),
            "an adoption instant between grid points must NOT be claimed as "
            "evaluated; the grid is discrete in adoption time")

        certified = []
        for state in states:
            times, samples, speeds = F.adoption_blend_samples(later, state)
            certified.append(F.path_clearance(MODEL, times, samples, speeds,
                                              ZONE).certified_clearance_m)
        certified = np.asarray(certified)
        adjacent = float(np.max(np.abs(np.diff(certified))))
        self.assertGreater(adjacent, 0.0,
                           "the adoption state must actually matter, else the "
                           "grid would be meaningless")
        self.assertLess(adjacent, 0.005,
                        "measured adoption sensitivity between adjacent grid "
                        "states; informational, not a bound")
        self.assertGreater(float(np.min(certified)), F.CLEARANCE_MARGIN_M)

        # Informational, and explicitly NOT a proof for all instants: the
        # off-grid adoption state is evaluated here and also clears the
        # margin, and sits inside the grid's own measured envelope.
        times, samples, speeds = F.adoption_blend_samples(later, off_grid)
        between = F.path_clearance(MODEL, times, samples, speeds,
                                   ZONE).certified_clearance_m
        self.assertGreater(between, F.CLEARANCE_MARGIN_M)
        self.assertGreaterEqual(between, float(np.min(certified)) - adjacent)
        self.assertLessEqual(between, float(np.max(certified)) + adjacent)

    def test_decisions_are_deterministic(self):
        for case in K.CASES:
            with self.subTest(case=case):
                first = K.build_case(case, P0)
                second = K.build_case(case, P0)
                for left, right in zip(first["candidates"], second["candidates"]):
                    a = decide(left).as_dict()
                    b = decide(right).as_dict()
                    for payload in (a, b):
                        payload.pop("processing_latency_s")
                    self.assertEqual(a, b)

    def test_measured_clearance_applies_no_margin(self):
        measured = F.measured_clearance(MODEL, P0, ZONE)
        direct = G.configuration_clearance(MODEL, P0, ZONE)
        self.assertEqual(measured.as_dict(), direct.as_dict())

    def test_processing_latency_is_inside_the_declared_bound(self):
        for case in K.CASES:
            for candidate in K.build_case(case, P0)["candidates"]:
                decision = decide(candidate)
                self.assertLess(decision.processing_latency_s,
                                F.MAX_FILTER_S_PER_CANDIDATE,
                                f"{case} chunk {candidate.index}")

    def test_executed_cases_are_exactly_the_safe_ones(self):
        self.assertEqual(K.EXECUTED_CASES, ("Z0", "Z4", "Z5"))
        for case in K.CASES:
            built = K.build_case(case, P0)
            self.assertEqual(built["executed"], case in K.EXECUTED_CASES, case)
            if not built["executed"]:
                self.assertEqual(built["plan"], [],
                                 f"{case} must have no publishable plan")

    def test_unknown_case_is_refused(self):
        with self.assertRaises(ValueError):
            K.build_case("Z9", P0)


# --------------------------------------------------------------------------
# The campaign must refuse to launch before the manual freeze
# --------------------------------------------------------------------------

class ContractGuardTests(unittest.TestCase):

    def test_draft_contract_blocks_the_campaign(self):
        contract = C.REPO / "docs/chunk_safety/CS03_ZONES_CONTRACT.md"
        self.assertTrue(contract.is_file(), "the CS3 contract must exist")
        banner = "\n".join(contract.read_text().splitlines()[:6])
        if "**Status: FROZEN" in banner and "NOT FROZEN" not in banner:
            self.skipTest("manual freeze completed; draft refusal is inapplicable")
        script = pathlib.Path(__file__).with_name("cs3_campaign.py")
        with tempfile.TemporaryDirectory() as tmp:
            evidence = pathlib.Path(tmp) / "must_not_exist"
            proc = subprocess.run([sys.executable, str(script), "--evidence",
                                   str(evidence)], capture_output=True,
                                  text=True, timeout=120)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertFalse(evidence.exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
