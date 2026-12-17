"""Exact finite-motion witnesses and near-axis counterexamples."""
from copy import deepcopy
import math
import unittest

from axial_proof import prove
from test_bench import v


def linkage(active="cylindrical"):
    locations = {1: 0., 2: -2., 3: 1., 4: 2., 5: 7.}
    bodies = [dict(id=i, geometry=dict(type="rigid3", pose=dict(
        translation=v(0., 0., z), rotation=dict(vector=[0.] * 3)))) for i, z in locations.items()]
    joints, equations = [], []

    def add(i, kind, a, b, axis):
        p = 1.5 * i
        joints.append(dict(id=i, type=kind, a=a, b=b, axis=axis, origin=[0., 0., p]))

        def end(body):
            return dict(origin=v(0., 0., p - locations[body]), direction=v(*axis))

        equations.append(dict(id=i, kind=dict(type=kind, a=a, b=b, a_axis=end(a), b_axis=end(b))))

    add(1, active, 1, 5, [0., 0., -1.])
    add(2, "revolute", 2, 1, [0., 0., 1.])
    add(3, "prismatic", 3, 2, [math.sqrt(.5), -math.sqrt(.5), 0.])
    add(4, "revolute", 3, 4, [0., 0., -1.])
    return dict(joints=joints, rawModel=dict(entities=bodies, constraints=equations),
                welds=[[4, 5]], sourceIssues=[])


class AxialInvariant(unittest.TestCase):
    def test_both_directions_include_reversed_edges_and_a_weld(self):
        for active, axis in [("cylindrical", "slide"), ("prismatic", None)]:
            scene = linkage(active)
            snapshot = deepcopy(scene)
            for target in [-1., .1]:
                witness = prove(scene, 1, axis, target)
                self.assertEqual(witness["kind"], "axial_invariant")
                self.assertEqual(witness["value"], 0.)
                self.assertEqual(witness["gap"], abs(target))
                self.assertEqual(witness["path"], [2, 3, 4])
            self.assertIsNone(prove(scene, 1, axis, 0.))
            self.assertIsNone(prove(scene, 1, axis, 1e-10))
            self.assertEqual(snapshot, scene)

    def test_no_near_parallel_or_near_orthogonal_shortcut(self):
        # A 1e-14 tilt and a 1e13 stroke can contribute 0.1 axial displacement.
        for index, component in [(0, 0), (1, 1), (2, 2)]:
            for tilt in (1e-14, math.ulp(0.)):
                scene = linkage()
                scene["joints"][index]["axis"][component] = tilt
                k = scene["rawModel"]["constraints"][index]["kind"]
                for side in ["a_axis", "b_axis"]:
                    k[side]["direction"]["xyz"[component]] = tilt
                self.assertIsNone(prove(scene, 1, "slide", .1))

    def test_transverse_cylinder_locks_rotation_and_the_parallel_slide(self):
        scene = linkage()
        scene["joints"][2]["axis"] = [1., 0., 0.]
        k = scene["rawModel"]["constraints"][2]["kind"]
        for key in ("a_axis", "b_axis"):
            k[key]["direction"] = v(1., 0., 0.)
        scene["joints"][2]["type"] = k["type"] = "cylindrical"
        self.assertIsNotNone(prove(scene, 1, "slide", .1))
        self.assertEqual(prove(scene, 3, "rotation", .1)["normal"], "z")
        scene["joints"][3]["type"] = scene["rawModel"]["constraints"][3]["kind"]["type"] = "cylindrical"
        self.assertIsNone(prove(scene, 1, "slide", .1))

    def test_cylinders_need_matching_locked_components_for_multiple_gaps(self):
        for index, axis in [(1, "slide"), (2, "rotation")]:
            scene = linkage()
            joint = scene["joints"][index]
            joint["type"] = scene["rawModel"]["constraints"][index]["kind"]["type"] = "cylindrical"
            if index == 2:
                other = scene["joints"][3]
                other["type"] = "cylindrical"
                other["axis"] = [1., 0., 0.]
                k = scene["rawModel"]["constraints"][3]["kind"]
                k["type"] = "cylindrical"
                for key in ("a_axis", "b_axis"):
                    k[key]["direction"] = v(1., 0., 0.)
            self.assertIsNone(prove(scene, 1, "slide", .1))
            joint["coordinateLimits"] = {axis: dict(min=0., max=1e-15)}
            self.assertIsNone(prove(scene, 1, "slide", .1))
            joint["coordinateLimits"][axis]["max"] = 0.
            self.assertIsNotNone(prove(scene, 1, "slide", .1))
            joint["unmappedLimits"] = {"other": {}}
            self.assertIsNone(prove(scene, 1, "slide", .1))

    def test_unsupported_or_discrepant_paths_are_inconclusive(self):
        scene = linkage()
        self.assertIsNone(prove(scene, 1, "rotation", .1))
        self.assertIsNone(prove(scene, 3, "slide", .1))
        self.assertIsNone(prove(scene, 1, "slide", math.inf))
        for change in ("spherical", "roll", "ref", "offset", "weld", "anchor", "axis", "source"):
            scene = linkage()
            equation = scene["rawModel"]["constraints"][2]["kind"]
            if change == "spherical":
                scene["joints"][2]["type"] = equation["type"] = change
            elif change == "roll":
                equation["roll"] = 1e-14
            elif change == "ref":
                equation["a_ref"] = v(1., 0., 0.)
            elif change == "offset":
                scene["rawModel"]["constraints"][1]["kind"]["offset"] = 1.
            elif change == "weld":
                scene["welds"] = []
            elif change == "anchor":
                equation["a_axis"]["origin"]["z"] += .1
            elif change == "axis":
                equation["a_axis"]["direction"]["z"] = 1e-15
            else:
                scene["sourceIssues"].append(dict(axisSin=.01))
            self.assertIsNone(prove(scene, 1, "slide", .1), change)


if __name__ == "__main__":
    unittest.main()
