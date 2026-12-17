"""Synthetic coverage of frame rebasing, unwrapping and cylinder stop evidence."""
from copy import deepcopy
import math
import unittest
from unittest.mock import patch

import numpy as np

from bench_check import Checker, rotation
from bench_coordinates import evaluate
from bench_cylinder_limits import probes
from bench_tracking import cylinder_block, tracking_input
from fusion_adapter import convert
from test_bench import example, v


def bounds(lo, hi):
    return dict(is_minimum_value_enabled=lo is not None, is_maximum_value_enabled=hi is not None,
                minimum_value=lo, maximum_value=hi)


def assembly(flipped=False):
    data = example()
    joint = data["joints"]["j"]
    joint.update(angle=dict(value=0.), is_flipped=flipped)
    first = joint["geometry_or_origin_one"]
    if flipped:
        first.update(primary_axis_vector=v(0, 0, -1), tertiary_axis_vector=v(0, -1, 0))
    first["origin"] = v(2, 0, 3)
    joint["joint_motion"].update(joint_type="CylindricalJointType", slide_limits=bounds(1., 4.),
                                 rotation_limits=bounds(-.5, 1.))
    return data


class CylinderLimits(unittest.TestCase):
    def test_flipped_source_reverses_bounds_on_both_axes(self):
        for flipped in [True, False]:
            scene = convert("fixture", assembly(flipped))
            j = scene["joints"][0]
            self.assertIsNone(j["min"])
            self.assertIsNone(j["max"])
            low, high = (-1., .5) if flipped else (-.5, 1.)
            l, h = (-3., 0.) if flipped else (0., 3.)
            self.assertEqual(tracking_input(scene)["limits"], [
                dict(joint_id=1, coordinate="rotation", min=low, max=high),
                dict(joint_id=1, coordinate="slide", min=l, max=h)])
            self.assertEqual(j["coordinateLimits"]["slide"]["limitSource"]["axisSign"],
                             -1 if flipped else 1)
            self.assertEqual(list(probes(j, "slide", "bounds")), [
                (-1, "bound", -3.), (-1, "guard", -3.0001), (1, "guard", .0001)
            ] if flipped else [(-1, "guard", -.0001), (1, "bound", 3.), (1, "guard", 3.0001)])

    def test_one_sided_slide_and_nonzero_mounted_phase(self):
        data = assembly(True)
        r = data["joints"]["j"]
        r["joint_motion"].update(slide_limits=bounds(None, 2.), rotation_limits=bounds(4., 6.))
        r["angle"]["value"] = 1.
        limits = convert("fixture", data)["joints"][0]["coordinateLimits"]
        self.assertEqual(limits["slide"]["min"], -1.)
        self.assertIsNone(limits["slide"]["max"])
        self.assertAlmostEqual(limits["rotation"]["max"], math.tau - 5.)
        self.assertAlmostEqual(limits["rotation"]["min"], math.tau - 7.)
        self.assertEqual(limits["rotation"]["limitSource"]["winding"], 1)

    def test_no_partial_mapping_of_uncertain_interval(self):
        for reason in ["wrongFlip", "ambiguous", "single", "outside", "nonZ", "offAxis"]:
            data = assembly()
            r = data["joints"]["j"]
            if reason == "wrongFlip":
                r["is_flipped"] = True
            elif reason == "ambiguous":
                r["joint_motion"]["rotation_limits"] = bounds(0., math.tau)
            elif reason == "single":
                r["joint_geometry"] = r.pop("geometry_or_origin_two")
            elif reason == "outside":
                r["joint_motion"]["slide_limits"] = bounds(2., 3.)
            elif reason == "nonZ":
                r["joint_motion"]["rotation_axis"] = "XAxisJointDirection"
            else:
                r["geometry_or_origin_one"]["origin"]["x"] += .01
            scene = convert("fixture", data)
            j = scene["joints"][0]
            self.assertEqual(set(j["unmappedLimits"]), {"slide_limits", "rotation_limits"})
            self.assertNotIn("coordinateLimits", j)
            with self.assertRaisesRegex(ValueError, "unmapped source"):
                tracking_input(scene)

    def test_passive_source_frame_validation_and_continuous_turn(self):
        data = assembly(True)
        data["joints"]["j"]["joint_motion"]["rotation_limits"] = bounds(-1., 4.)
        checker = Checker(convert("fixture", data))
        phases = {}
        for angle, slide, hits in [(1., 1., []), (3., 2., []), (3.9, 1., []),
                                   (4.1, 0., [1]), (3.8, -1., [1])]:
            pose = dict(checker.start)
            r = rotation([0., 0., angle])
            pose[2] = (np.array([2., 0., slide]) + r[:, 0], r)
            cm, rad, bad = checker.verify(pose, phases=phases)
            self.assertLess(max(cm, rad), 1e-12)
            self.assertAlmostEqual(phases[1], -angle)
            self.assertEqual(bad, hits)

    def test_active_bound_must_match_joint_axis_and_accepted_coordinate(self):
        scene = convert("fixture", assembly())
        c = Checker(scene)
        result = dict(requested=-.1, reached=False, stopped="joint_limit", coordinate="slide",
                      applied=0., blocking_joint=1, blocking_coordinate="slide", steps=0,
                      report=dict(entities=scene["rawModel"]["entities"]))
        with (patch("bench_coordinates.trace", return_value=[dict(frames=[], result=result)]),
              patch("bench_tracking.trace", return_value=[dict(frames=[], result=result)])):
            args = (None, 1., scene, 1, "slide", -.1, c, 1)
            self.assertEqual(evaluate(*args)["status"], "blocked_active")
            result["blocking_coordinate"] = "rotation"
            self.assertEqual(evaluate(*args)["status"], "unverified_stop")
            result.update(blocking_coordinate="slide", applied=-.01)
            with self.assertRaisesRegex(ValueError, "initial coordinate"):
                evaluate(*args)

    def test_passive_control_retries_at_half_distance_and_requires_source_violation(self):
        data = assembly()
        duplicate = deepcopy(data["joints"]["j"])
        duplicate["name"] = "Cyl2"
        duplicate["joint_motion"].pop("slide_limits")
        duplicate["joint_motion"].pop("rotation_limits")
        data["joints"]["c"] = duplicate
        scene = convert("fixture", data)
        scene["driver"] = "2.slide"
        checker = Checker(scene)
        entities = scene["rawModel"]["entities"]
        stats = dict(components=1, solved_components=1, reused_components=0, rigid_groups=2,
                     affected_components=[1], affected_entities=[2, 3])
        stop = dict(stopped="joint_limit", reached=False, coordinate="slide", applied=0.,
                    blocking_joint=1, blocking_coordinate="slide", report=dict(entities=entities))

        def control(cli, timeout, current, targets):
            probe, = targets
            self.assertNotIn("slide", current["joints"][0]["coordinateLimits"])
            if abs(probe) > .00005:
                return [dict(result=dict(stop, blocking_coordinate="rotation"), frames=[])]
            moved = deepcopy(entities)
            for entity in moved[1:]:
                entity["geometry"]["pose"]["translation"]["z"] = probe
            report = dict(entities=moved, outcome="converged", stats=stats, dof_remaining=1)
            return [dict(result=dict(report=report, reached=True, applied=probe),
                         frames=[dict(report=report)])]

        with patch("bench_tracking.trace", side_effect=control):
            proof = cylinder_block(None, 1., scene, checker, -.1, stop, [], {}, 1)
            self.assertEqual(proof["probe"], -.00005)
            violation, = proof["violations"]
            self.assertEqual((violation["joint"], violation["coordinate"]), (1, "slide"))
            self.assertAlmostEqual(violation["projected"], .99995)
            self.assertIsNone(cylinder_block(None, 1., scene, checker, .1, stop, [], {}, 1))
            self.assertIn("slide", scene["joints"][0]["coordinateLimits"])


if __name__ == "__main__":
    unittest.main()
