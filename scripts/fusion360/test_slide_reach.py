"""RRPR witnesses use full input intervals, independent of the solver."""
import math
import unittest

import numpy as np

from bench_check import rotation
from slide_reach import proof


def loop():
    def joint(i, a, b, p):
        return dict(id=i, a=a, b=b, type="revolute", axis=[0., 0., 1.], origin=p)

    o = joint(2, 1, 2, [0., 0., 1.])
    d = joint(5, 2, 3, [3., 0., 2.])
    guide = dict(id=7, a=3, b=4, type="prismatic", axis=[1., 0., 0.], origin=[8., 2., -7.])
    h = joint(3, 1, 4, [1., 0., 5.])
    return dict(joints=[o, d, guide, h], occurrences={})


class SlideReach(unittest.TestCase):
    def test_revolute_peak_between_reachable_endpoints_and_multiple_turns(self):
        scene = loop()
        for angle in (0., math.pi, -math.pi):
            self.assertIsNone(proof(scene, 5, angle, angle))
        for end in (math.pi, -math.pi, math.tau * 500):
            witness = proof(scene, 5, 0., end)
            self.assertEqual(witness["jointIds"], [2, 5, 7, 3])
            self.assertAlmostEqual(witness["gap"], 2.)
            self.assertAlmostEqual(abs(math.sin(witness["at"])), 1.)
            self.assertTrue(min(0., end) < witness["at"] < max(0., end))

    def test_transverse_offset_and_actuator_order_in_rotated_plane(self):
        scene = loop()
        _, d, _, h = scene["joints"]
        h["origin"] = [0., 1., -1.]
        matrix = rotation([0.1, 0.3, -0.7])
        for j in scene["joints"]:
            j["origin"] = matrix @ j["origin"] + [100., -25., 31.]
            j["axis"] = matrix @ j["axis"]
        self.assertIsNone(proof(scene, 5, 0., .1))
        p = proof(scene, 5, 0., -.1)
        self.assertAlmostEqual(p["offset"], 1.)
        self.assertAlmostEqual(p["gap"], 3 * math.sin(.1))
        d["a"], d["b"] = d["b"], d["a"]
        self.assertIsNone(proof(scene, 5, 0., -.1))
        self.assertAlmostEqual(proof(scene, 5, 0., .1)["gap"], p["gap"])

    def test_slide_interior_hole_and_outer_extension(self):
        scene = loop()
        for value in (0., 4., -2.):
            self.assertIsNone(proof(scene, 7, value, value))
        # The two arms may swap roles under a reversed traversal. Both
        # decompositions give the same triangle inequality shortfall.
        witness = proof(scene, 7, 0., 4.)
        self.assertAlmostEqual(witness["at"], 2.)
        self.assertAlmostEqual(witness["gap"], 2.)
        self.assertAlmostEqual(proof(scene, 7, 0., -2.1)["gap"], .1)
        guide = scene["joints"][2]
        guide["a"], guide["b"] = guide["b"], guide["a"]
        self.assertAlmostEqual(proof(scene, 7, 0., -4.)["at"], -2.)

    def test_weld_or_two_fixed_supports_can_close_the_loop(self):
        scene = loop()
        scene["joints"][-1]["a"] = 8
        self.assertIsNone(proof(scene, 5, 0., math.pi))
        scene["grounded"] = [8, 1]
        self.assertIsNotNone(proof(scene, 5, 0., math.pi))
        scene["grounded"] = []
        scene["occurrences"] = {"welded": dict(id=8, group=1)}
        self.assertIsNotNone(proof(scene, 5, 0., math.pi))
        scene["occurrences"]["welded"]["group"] = 4
        self.assertIsNone(proof(scene, 5, 0., math.pi))

    def test_no_proof_on_unsupported_or_degenerate_geometry(self):
        for mode in ("skew", "tilted", "cylinder", "roll", "collapse", "source"):
            scene = loop()
            o, d, guide, _ = scene["joints"]
            if mode == "skew":
                o["axis"] = [0., 1., 0.]
            elif mode == "tilted":
                guide["axis"] = [1., 0., 1e-7]
            elif mode == "cylinder":
                guide["type"] = "cylindrical"
            elif mode == "roll":
                guide["roll"] = .001
            elif mode == "collapse":
                d["origin"] = o["origin"]
            else:
                scene["sourceIssues"] = [dict(axisSin=1e-5)]
            self.assertIsNone(proof(scene, 5, 0., math.pi), mode)
        self.assertIsNone(proof(loop(), 5, 0., np.nan))


if __name__ == "__main__":
    unittest.main()
