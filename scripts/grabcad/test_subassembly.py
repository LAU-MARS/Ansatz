"""Synthetic tests for the station planner. No local GrabCAD models needed."""
import math
import unittest

from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt

from station_clips import checked_groups, clip
from subassembly import BIN, CLI, departure, helical_drive, mesh_data, turn_distance
from interference import bounds


class StationTests(unittest.TestCase):
    def test_remaining_singleton_and_stale_playback(self):
        parent = [dict(ids=[1, 2])]
        op = dict(ids=[2], active=[1, 2])
        group = dict(parent=0, members=[1, 2], steps=[op], remaining=[1])
        record = dict(groups=[group], operations=1, resolved=2, unresolved=0)
        self.assertEqual(checked_groups(record, parent), {0: group})
        for stale in (dict(record, resolved=1), dict(record, groups=[]),
                      dict(record, groups=[dict(group, steps=[op, op])])):
            with self.assertRaises(ValueError):
                checked_groups(stale, parent)
        op["checks"] = [dict(frames=[dict(status="uncertain")])]
        with self.assertRaises(ValueError):
            checked_groups(record, parent)

    def test_reject_invalid_drive(self):
        for lead, feed, travel in ((0., 1., 2.), (1., 2., 1.), (1., 1., math.inf)):
            with self.assertRaises(ValueError):
                helical_drive([0., 0., 1.], [0.]*3, lead, feed, travel)
        with self.assertRaises(ValueError):
            helical_drive([0., 0., 0.], [0.]*3, .4, 2., 4.)

    @unittest.skipUnless(CLI.exists(), "Build the release CLI first")
    def test_unwrapped_signed_helix_and_release(self):
        axis = [.6, 0., -.8]
        for sign in (1., -1.):
            drive = helical_drive(axis, [1., 5., -2.], sign*.5, 2.25, 5.)
            self.assertAlmostEqual(drive["turns"], 4.5*sign, places=6)
            for t, mm, revolutions in drive["samples"]:
                self.assertAlmostEqual(mm, .5*sign*revolutions, places=6)
                self.assertAlmostEqual(mm, 2.25*t, places=6)
            op = dict(ids=[2], active=[1, 2], action="unscrew", drive=drive,
                      offsets=[[3., 0., -4.]])
            motion = clip(op, {2: "丝杆"})
            start, release, end = motion["frames"]
            self.assertEqual(start["turns"], 0.)
            self.assertEqual(release["turns"], end["turns"])
            self.assertLess(release["t"], end["t"])
            self.assertAlmostEqual(math.hypot(*release["poses"][0]["translation"]), 2.25)
            self.assertEqual(end["poses"][0]["translation"], op["offsets"][0])

    @unittest.skipUnless((BIN / "sweep_edges").exists(), "Build the release planner examples first")
    def test_automatic_retreat_and_turn(self):
        # A box enters 0.6 mm into the left face of a taller block.
        pin = BRepPrimAPI_MakeBox(gp_Pnt(-.4, 1., 1.), 1., 1., 1.).Shape()
        wall = BRepPrimAPI_MakeBox(3., 3., 3.).Shape()
        data = mesh_data({1: pin, 2: wall}, .004)
        d, trials = departure(data, 1, bounds(pin), bounds(wall))
        self.assertEqual(len(trials), 6)
        self.assertEqual(d["axis"], [-1., 0., 0.])
        distance = turn_distance(data, 1, pin, wall, d["axis"], d["distance"], [0., 0., -3.])
        self.assertAlmostEqual(distance, .85)

    def test_closed_adjustment_does_not_remove_pad(self):
        drive = dict(turns=1., lead=1., engagement=1., axis=[0, 0, 1], center=[1, 2, 3],
                     duration_ms=800, residual=0.)
        op = dict(ids=[4, 11], active=[3, 4, 11], action="adjust", drive=drive,
                  offsets=[[0., 0., 1.]], remove=False)
        motion = clip(op, {4: "螺杆"})
        start, stop, end = motion["frames"]
        self.assertFalse(motion["remove"])
        self.assertEqual(stop["turns"], 1.)
        self.assertEqual(start["poses"], end["poses"])
        self.assertEqual(end["turns"], 0.)


if __name__ == "__main__":
    unittest.main()
