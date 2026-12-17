"""Regression tests use synthetic records only. Run via python scripts/fusion360/test_bench.py."""

from copy import deepcopy
import math
import unittest

import numpy as np

from bench import stroke
from bench_check import Checker, distance, poses, rotation
from bench_incremental import check_members, cycle_drivers
from fusion_adapter import convert, groups, rebase_limits
from loop_reach import planar_reach_violation, planar_sweep_violation


def v(x, y, z):
    return dict(x=x, y=y, z=z)


def example():
    def occurrence(point, grounded):
        transform = dict(origin=point, x_axis=v(1, 0, 0), y_axis=v(0, 1, 0), z_axis=v(0, 0, 1))
        return dict(is_grounded=grounded, transform=transform)

    def frame(z):
        return dict(type="JointGeometry", origin=v(2, 0, z), primary_axis_vector=v(0, 0, 1),
                    secondary_axis_vector=v(1, 0, 0), tertiary_axis_vector=v(0, 1, 0))

    joint = dict(name="Rev1", occurrence_two="stand", occurrence_one="shaft", parent_component="base",
                 joint_motion=dict(joint_type="RevoluteJointType", rotation_axis="ZAxisJointDirection"),
                 geometry_or_origin_two=frame(0), geometry_or_origin_one=frame(2), offset=dict(value=2))
    weld = dict(name="Rigid2", occurrence_two="shaft", occurrence_one="arm", parent_component="base",
                joint_motion=dict(joint_type="RigidJointType"))
    return dict(occurrences={"stand": occurrence(v(0, 0, 0), True), "shaft": occurrence(v(3, 0, 0), False),
                             "arm": occurrence(v(5, 0, 0), False)},
                root=dict(component="base"), tree=dict(root={"stand": {}, "shaft": {}, "arm": {}}),
                joints={"j": joint}, as_built_joints={"w": weld})


class Adapter(unittest.TestCase):
    def test_root_can_be_either_joint_endpoint(self):
        for key, body in [("occurrence_one", "b"), ("occurrence_two", "a")]:
            data = example()
            del data["joints"]["j"][key]
            mapped = convert("fixture", data)
            root = mapped["occurrences"]["root"]["id"]
            self.assertEqual(mapped["joints"][0][body], root)
            self.assertIn(root, mapped["grounded"])
            self.assertIn(f"missing {key} treated as grounded root", mapped["warnings"])
        del data["joints"]["j"]["occurrence_one"]
        with self.assertRaisesRegex(ValueError, "both joint occurrences"):
            convert("fixture", data)

    def test_welds_preserve_world_anchor_and_dof(self):
        scene = convert("fixture", example())
        self.assertFalse(scene["sourceIssues"])
        self.assertEqual(scene["welds"], [[2, 3]])
        self.assertEqual(scene["occurrences"]["arm"], {"id": 3, "group": 2})
        joint = scene["model"]["constraints"][-1]["kind"]
        self.assertEqual(joint["b_axis"]["origin"], v(-1, 0, 2))
        checker = Checker(scene)
        self.assertEqual(checker.mobility(), 1)
        self.assertEqual(checker.mobility(1), 0)
        self.assertEqual(groups([1, 2, 3], [(3, 2), (1, 3)]), {1: 1, 2: 1, 3: 1})

    def test_independent_geometry_and_drive(self):
        scene = convert("fixture", example())
        checker = Checker(scene)
        current = poses(scene["model"]["entities"])
        current[2] = (np.array([2., 1., 0.]), rotation([0, 0, math.pi / 2]))
        pos, turn, hits = checker.verify(current, 1, math.pi / 2)
        self.assertLess(max(pos, turn), 1e-12)
        self.assertFalse(hits)
        self.assertGreater(checker.verify(current, 1, 0)[1], 1)
        current[2][0][0] += .001
        self.assertGreater(checker.verify(current)[0], .0009)
        self.assertGreater(distance(current, checker.start)[1], 1)

    def test_inferred_reference_and_mismatch(self):
        source = example()
        source["occurrences"]["stand"]["is_grounded"] = False
        source["joints"]["j"]["offset"]["value"] = 0
        scene = convert("fixture", source)
        self.assertFalse(scene["grounded"])
        self.assertEqual(scene["references"], [1])
        self.assertEqual(scene["sourceIssues"][0]["positionCm"], 2)

    def test_slider_limits_and_unverified_range(self):
        source = example()
        j = source["joints"]["j"]
        j["joint_motion"] = dict(joint_type="SliderJointType", slide_direction="ZAxisJointDirection",
                                 slide_limits=dict(minimum_value=-.04, maximum_value=0,
                                                   is_maximum_value_enabled=True,
                                                   is_minimum_value_enabled=True))
        scene = convert("fixture", source)
        checker = Checker(scene)
        joint = scene["joints"][0]
        self.assertEqual(stroke(joint), [0., -.02, -.04, -.02, 0.])
        self.assertIsNone(stroke(dict(joint, min=.5, max=1)))
        current = deepcopy(checker.start)
        current[2][0][2] -= .05
        self.assertEqual(checker.verify(current, 1, -.05)[2], [1])
        current[2][0][1] += .1
        self.assertGreater(checker.verify(current, 1, -.05)[0], .09)

    def test_exported_gap_translates_limits_instead_of_rejecting_snapshot(self):
        source = example()
        j = source["joints"]["j"]
        j["geometry_or_origin_one"]["origin"]["z"] = 7
        j["joint_motion"] = dict(joint_type="SliderJointType", slide_direction="ZAxisJointDirection",
                                 slide_limits=dict(minimum_value=2., maximum_value=7.,
                                                   is_maximum_value_enabled=True,
                                                   is_minimum_value_enabled=True))
        joint = convert("fixture", source)["joints"][0]
        self.assertEqual((joint["min"], joint["max"]), (-3., 2.))
        self.assertEqual(joint["limitSource"]["snapshotValue"], 5.)
        self.assertEqual(joint["limitSource"]["sourceMin"], 2.)

    def test_revolution_angle_at_export_and_ambiguous_turn(self):
        source = example()
        j = source["joints"]["j"]
        j["geometry_or_origin_one"]["secondary_axis_vector"] = v(0, 1, 0)
        j["angle"] = dict(value=math.pi / 4)
        j["joint_motion"]["rotation_limits"] = dict(
            minimum_value=0., maximum_value=math.pi, is_maximum_value_enabled=True,
            is_minimum_value_enabled=True)
        joint = convert("fixture", source)["joints"][0]
        self.assertAlmostEqual(joint["min"], -math.pi / 4)
        self.assertAlmostEqual(joint["max"], 3 * math.pi / 4)
        evidence = dict(method="frame_phase", phase=-math.pi, mounting=math.pi)
        unique = rebase_limits(math.pi, math.tau, evidence)
        self.assertEqual(unique["limitSource"]["snapshotValue"], math.tau)
        self.assertEqual(unique["min"], -math.pi)
        ambiguous = rebase_limits(0., math.tau, evidence)
        self.assertEqual(ambiguous["limitSource"]["method"], "assumed_zero")

    def test_as_built_lid_signed_passive_limit(self):
        source = example()
        joint = source["joints"].pop("j")
        joint["joint_geometry"] = dict(origin=v(3, 0, 0), primary_axis_vector=v(-1, 0, 0),
                                       secondary_axis_vector=v(0, 0, 1), tertiary_axis_vector=v(0, 1, 0))
        for key in ("geometry_or_origin_one", "geometry_or_origin_two", "offset"):
            del joint[key]
        joint["joint_motion"]["rotation_limits"] = dict(
            minimum_value=0., maximum_value=math.radians(65), rest_value=0.,
            is_minimum_value_enabled=True, is_maximum_value_enabled=True, is_rest_value_enabled=True)
        source["as_built_joints"]["j"] = joint
        scene = convert("fixture", source)
        self.assertEqual(scene["joints"][0]["limitSource"]["method"], "assumed_zero")
        checker = Checker(scene)
        for degrees, expected in [(-5, [1]), (0, []), (5, []), (65, []), (66, [1])]:
            # The lid's front edge lies along +Z. Raising it about -X is
            # positive travel. Verify without passing an active drive.
            current = deepcopy(checker.start)
            current[2] = (current[2][0], rotation([-math.radians(degrees), 0, 0]))
            position, angle, hits = checker.verify(current)
            self.assertLess(max(position, angle), 1e-12)
            self.assertEqual(hits, expected)

    def test_nested_transform_and_missing_body(self):
        source = example()
        source["tree"]["root"] = {"stand": {}, "shaft": {"arm": {}}}
        source["occurrences"]["shaft"]["transform"].update(x_axis=v(0, 1, 0), y_axis=v(-1, 0, 0))
        scene = convert("fixture", source)
        actual = scene["rawModel"]["entities"][2]["geometry"]["pose"]["translation"]
        self.assertEqual(actual, v(3, 5, 0))
        with self.assertRaises(ValueError):
            Checker(scene).verify({})

    def test_merged_members_and_cache(self):
        scene = convert("fixture", example())
        start = poses(scene["rawModel"]["entities"])
        merged = poses(scene["model"]["entities"])
        after = deepcopy(start)
        after[2] = (np.array([2., 1., 0.]), rotation([0, 0, math.pi / 2]))
        after[3] = (np.array([2., 3., 0.]), rotation([0, 0, math.pi / 2]))
        stats = dict(rigid_groups=2, solved_components=1, reused_components=0, components=1,
                     affected_components=[0], affected_entities=[2, 3])
        check_members(merged, start, scene["welds"], after, stats, start)
        stats["affected_entities"] = [2]
        with self.assertRaisesRegex(ValueError, "untouched"):
            check_members(merged, start, scene["welds"], after, stats, start)
        after[3][0][2] += .01
        with self.assertRaisesRegex(ValueError, "weld"):
            check_members(merged, start, scene["welds"], after, stats)

    def test_cycle_detection_skips_parallel_pair_and_branch(self):
        def edge(a, b):
            return dict(a=a, b=b, drivable=True)

        scene = dict(occurrences={}, joints=[edge(1, 2), edge(2, 1), edge(2, 3), edge(3, 4)])
        self.assertEqual(list(cycle_drivers(scene)), [])
        scene["joints"].append(edge(2, 4))
        self.assertEqual(list(cycle_drivers(scene)), scene["joints"][2:])


class PlanarReach(unittest.TestCase):
    def setUp(self):
        # AB and BC are unit links. D is halfway along AC at the snapshot.
        # Pivots at arbitrary axial depths must project into the same plane.
        def hinge(i, a, b, point):
            return dict(id=i, a=a, b=b, origin=point, axis=[0, 0, 1], type="revolute")

        self.a = hinge(1, 1, 2, [-1, 0, 13])
        self.b = hinge(2, 2, 3, [0, 0, -2])
        self.c = hinge(3, 4, 3, [0, 1, 1])
        self.d = hinge(4, 5, 4, [-.5, .5, 4])
        self.d["axis"] = [0, 0, -1]
        self.scene = dict(occurrences={"weld": dict(id=5, group=1)},
                          joints=[self.a, self.b, self.c, self.d, hinge(5, 2, 6, [7, 0, 1])])

    def test_outer_reach_and_signed_input(self):
        self.assertIsNone(planar_reach_violation(self.scene, 2, 0))
        self.assertIsNone(planar_reach_violation(self.scene, 2, math.pi / 4))
        report = planar_reach_violation(self.scene, 2, -math.pi / 2)
        self.assertEqual(report["jointIds"], [1, 2, 3, 4])
        self.assertAlmostEqual(report["required"], 2.)
        self.assertAlmostEqual(report["maximum"], math.sqrt(2))
        self.assertAlmostEqual(report["gap"], 2 - math.sqrt(2))
        self.b["a"], self.b["b"] = 3, 2
        self.assertIsNone(planar_reach_violation(self.scene, 2, -math.pi / 2))
        reverse = planar_reach_violation(self.scene, 2, math.pi / 2)
        self.assertAlmostEqual(reverse["gap"], report["gap"])

    def test_inner_reach_in_rotated_plane(self):
        self.d["origin"] = [-2, 1, 4]
        r = rotation([.2, .6, -.1])
        for j in self.scene["joints"]:
            j["origin"] = r @ j["origin"] + [10, 23, -2]
            j["axis"] = r @ j["axis"]
        report = planar_reach_violation(self.scene, 2, math.pi / 2)
        self.assertAlmostEqual(report["required"], 0.)
        self.assertAlmostEqual(report["minimum"], 2 - math.sqrt(2))
        self.assertAlmostEqual(report["gap"], report["minimum"])

    def test_only_closed_parallel_revolute_loops(self):
        self.c["axis"] = [0, 1, 0]
        self.assertIsNone(planar_reach_violation(self.scene, 2, -math.pi / 2))
        self.c["axis"] = [0, 0, 1]
        self.c["type"] = "prismatic"
        self.assertIsNone(planar_reach_violation(self.scene, 2, -math.pi / 2))
        self.c["type"] = "revolute"
        self.scene["occurrences"].clear()
        self.assertIsNone(planar_reach_violation(self.scene, 2, -math.pi / 2))

    def test_duplicate_link_does_not_mask_four_bar(self):
        # Two parallel copies of BC create a collapsed cycle beside ABCD.
        self.scene["joints"][:0] = [dict(self.b, id=6, b=7, origin=[0, 0, 8]),
                                    dict(self.c, id=7, b=7, origin=[0, 1, 8])]
        report = planar_reach_violation(self.scene, 2, -math.pi / 2)
        self.assertEqual(report["jointIds"], [1, 2, 3, 4])
        self.assertIsNone(planar_reach_violation(self.scene, 2, math.pi / 4))

    def test_narrow_gap_between_reachable_endpoints(self):
        # AC peaks at 2 cm. A 0.00006 cm shortfall is invisible at each
        # endpoint and at the midpoint of this asymmetric input interval.
        gap = 6e-5
        s = math.sqrt(2 * (1 - gap / 2) ** 2 - 1)
        self.d["origin"] = [(s - 1) / 2, (1 - s) / 2, 4]
        begin, end = map(math.radians, [268, 276])
        for angle in (begin, end, (begin + end) / 2):
            self.assertIsNone(planar_reach_violation(self.scene, 2, angle))
        for lo, hi in ((begin, end), (end, begin), (begin, end + 500 * math.tau)):
            report = planar_sweep_violation(self.scene, 2, lo, hi)
            self.assertAlmostEqual(report["target"], math.radians(270))
            self.assertAlmostEqual(report["gap"], gap)
        self.assertIsNone(planar_sweep_violation(self.scene, 2, end, end + .1))

    def test_inner_gap_on_reverse_sweep(self):
        self.d["origin"] = [-2, 1, 4]
        report = planar_sweep_violation(self.scene, 2, math.pi, 0.)
        self.assertAlmostEqual(report["target"], math.pi / 2)
        self.assertAlmostEqual(report["required"], 0.)
        self.assertAlmostEqual(report["gap"], report["minimum"])


if __name__ == "__main__":
    unittest.main()
