"""Regression cases for the STEP evidence and the batch graph adapter."""
import unittest

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from check_path import candidates, interval
from fit import separated
from interference import bounds, common
from plan_batch import make_graphs
from witness import Body, find


def cylinder(r, z=-1., height=5.):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0., 0., z), gp_Dir(0., 0., 1.)), r, height).Shape()


def sleeve(radius):
    return BRepAlgoAPI_Cut(cylinder(4., 0., 3.), cylinder(radius)).Shape()


def probe(i, solid):
    box = bounds(solid)
    return Body(i, dict(min=box[:3], max=box[3:]), solid)


class Fits(unittest.TestCase):
    def test_pin_in_bore(self):
        pin = cylinder(2.)
        for radius, clear in [(2., True), (2.5, True), (1.9, False)]:
            bush = sleeve(radius)
            verified = separated(pin, bush, [0., 0., 1.], [0., 0., 0.], 2., True)
            self.assertEqual(verified is not None, clear)
            self.assertEqual(common(pin, bush)["status"] == "clear", clear)
            self.assertEqual(find(probe(1, pin), probe(2, bush), 16) is None, clear)

    def test_shoulders_and_reversal(self):
        pin = cylinder(2.)
        bush = sleeve(2.)
        self.assertIsNotNone(separated(bush, pin, [0., 0., -1.], [0., 0., 0.], 2., False))
        self.assertIsNone(separated(cylinder(2.1), bush, [0., 0., 1.], [0., 0., 0.], 2., True))

    def test_touch_is_not_overlap(self):
        def box(x):
            return BRepPrimAPI_MakeBox(gp_Pnt(x, 0, 0), 1., 1., 1.).Shape()
        self.assertEqual(common(box(0.), box(1.))["status"], "clear")
        self.assertEqual(common(box(0.), box(.999))["status"], "overlap")


class Motion(unittest.TestCase):
    def setUp(self):
        self.a = dict(id=1, min=[0, 0, 0], max=[1, 1, 1])
        self.b = dict(id=2, min=[1, 0, 0], max=[2, 1, 1])

    def graphs(self, status, volume, fits=(), points=()):
        axes = [dict(axis=[1, 0, 0])]
        audit = dict(pairs=[dict(a=1, b=2, status=status, volume_mm3=volume)])
        return make_graphs(axes, [[[1, 2]]], audit, fits, [], [self.a, self.b], points)

    def test_empty_warning_only_opens_outward_direction(self):
        forward, reverse = self.graphs("uncertain", 0)
        self.assertEqual(forward["edges"], [(1, 2)])
        self.assertEqual(reverse["edges"], [(2, 1)])
        self.assertEqual(len(self.graphs("uncertain", 1e-12)[0]["edges"]), 2)

    def test_witness_overrides_mesh_and_cylinder(self):
        fit = [dict(direction=0, a=1, b=2)]
        self.assertFalse(self.graphs("clear", 0, fit)[0]["edges"])
        for graph in self.graphs("clear", 0, fit, [dict(a=1, b=2)]):
            self.assertEqual(graph["edges"], [(1, 2), (2, 1)])

    def test_step_excludes_group_and_previous_removals(self):
        self.assertEqual(interval(self.a, self.b, [4, 0, 0]), (0., .5))
        self.assertEqual(interval(self.b, self.a, [-4, 0, 0]), (0., .5))
        steps = [dict(ids=[1, 2], offset=[4, 0, 0]), dict(ids=[3], offset=[-4, 0, 0])]
        parts = [(self.a, None), (self.b, None), (dict(min=[3, 0, 0], max=[4, 1, 1]), None)]
        first, second = candidates(steps, parts)
        self.assertEqual([(p["a"], p["b"]) for p in first["pairs"]], [(1, 3), (2, 3)])
        self.assertFalse(second["pairs"])


if __name__ == "__main__":
    unittest.main()
