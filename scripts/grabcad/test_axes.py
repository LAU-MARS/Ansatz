"""Synthetic OCP geometry checks. No GrabCAD files are needed."""

import math
import unittest
from unittest.mock import patch

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

import axes


def directions(*solids):
    parts = [dict(id=i, occurrence=[i]) for i in range(1, len(solids) + 1)]
    with patch.object(axes, "leaves", return_value=zip(parts, solids)):
        return axes.extract("synthetic.step", parts)


def cylinder(start, radius, length, reverse=False, offset=0):
    # A line away from the origin with direction (0.6, 0.8, 0).
    point = gp_Pnt(2 + .6 * start, -4 + .8 * start, 1 + offset)
    direction = gp_Dir(-3, -4, 0) if reverse else gp_Dir(3, 4, 0)
    return BRepPrimAPI_MakeCylinder(gp_Ax2(point, direction), radius, length).Shape()


class AxisTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sleeve = BRepAlgoAPI_Cut(cylinder(0, 4, 10), cylinder(-1, 2, 12)).Shape()

    def test_opposite_normals_and_world_axes(self):
        box = BRepPrimAPI_MakeBox(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1), gp_Dir(3, 4, 0)),
                                  1, 2, 3).Shape()
        groups = directions(box)
        self.assertEqual([g.axis for g in groups[:3]], list(axes.WORLD))
        self.assertEqual(groups[2].record()["ids"], [1])
        self.assertEqual([g.record()["kind"] for g in groups[3:]], ["plane", "plane"])
        for group in groups:
            self.assertAlmostEqual(math.hypot(*group.axis), 1.0)

    def test_reversed_pin_and_parallel_features(self):
        groups = directions(self.sleeve, cylinder(9, 1.9, 8, reverse=True),
                            cylinder(0, 1.9, 8, offset=.01), cylinder(10, 1.9, 2))
        self.assertEqual(len(groups), 4)
        self.assertEqual(groups[3].pairs, {(1, 2)})
        self.assertEqual(groups[3].record()["kind"], "coaxial")
        self.assertEqual(groups[3].record()["ids"], [1, 2])
        self.assertLess(math.dist(groups[3].axis, (.6, .8, 0)), 1e-12)

    def test_coaxial_pair_survives_candidate_limit(self):
        extras = [BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(1, 0, i)), 1, 5).Shape()
                  for i in range(1, 16)]
        groups = directions(self.sleeve, cylinder(0, 1.9, 8), *extras)
        self.assertEqual(len(groups), 15)
        self.assertEqual(groups[3].pairs, {(1, 2)})


if __name__ == "__main__":
    unittest.main()
