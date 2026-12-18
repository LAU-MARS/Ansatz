"""Synthetic checks for the die screw model. No GrabCAD data required."""

import unittest

from OCP.BOPAlgo import BOPAlgo_COMMON, BOPAlgo_CUT, BOPAlgo_FUSE

from die_threads import (FAMILIES, blockers, boolean, bounds, candidate, fillet_tool,
                         tube, verify_envelope, volume, y_cylinders)


class ThreadTests(unittest.TestCase):
    center = (11., 0., -3.)

    def assembly(self, sign):
        shaft = tube(self.center, sign, 0, 20, 4.)
        head = tube(self.center, sign, 20, 28, 6.5)
        screw = boolean(shaft, head, BOPAlgo_FUSE)
        stock = tube(self.center, sign, -10, 13.5, 10.)
        hole = tube(self.center, sign, -11, 14, 3.4)
        plate = boolean(stock, hole, BOPAlgo_CUT)
        # The off-axis post clears the shaft but intercepts the head.
        post = tube((16., 0., -3.), sign, 50, 53, .4)
        solids = {5: plate, 16: screw, 19: post}
        boxes = {i: bounds(s) for i, s in solids.items()}
        cylinders = {i: list(y_cylinders(i, s)) for i, s in solids.items()}
        common = boolean(plate, screw, BOPAlgo_COMMON)
        audit = {(5, 16): dict(status="overlap", volume_mm3=volume(common)[0])}
        return solids, boxes, cylinders, audit

    def test_extraction_toward_head(self):
        for sign in (-1, 1):
            setup = self.assembly(sign)
            move = candidate(16, "SC GOST 11738 M8x20.109", FAMILIES[1], *setup)
            self.assertEqual(move["axis"], [0, sign, 0])
            self.assertAlmostEqual(move["engagement"], 13.5)
            self.assertAlmostEqual(move["turns"], 10.8)
            self.assertEqual(move["blockers"], [19])
            solids, boxes = setup[:2]
            stops = blockers(solids, boxes, 16, None, self.center, sign, move["envelope"], 54)
            self.assertEqual(stops, [5, 19])

    def test_reject_wrong_length_and_undersized_envelope(self):
        setup = self.assembly(1)
        with self.assertRaises(ValueError):
            candidate(16, "SC GOST 11738 M8x25.109", FAMILIES[1], *setup)
        with self.assertRaises(ValueError):
            verify_envelope(setup[0][16], self.center, 1, [(0., 20., 4.), (20., 28., 6.)])

    def test_guide_fillet_is_part_of_sweep(self):
        bands = [(0., 8., 3.), (8., 20., 4.5), (20.6, 25., 6.5)]
        rounded = fillet_tool(self.center, 1, bands)
        # A cylindrical 9 mm relief alone leaves a lip under the head.
        guide = boolean(tube(self.center, 1, 19, 20.6, 8.),
                        tube(self.center, 1, 18, 21, 4.5), BOPAlgo_CUT)
        self.assertIsNotNone(boolean(guide, rounded, BOPAlgo_COMMON))
        relieved = boolean(guide, rounded, BOPAlgo_CUT)
        for solid, expected in [(guide, [5]), (relieved, [])]:
            self.assertEqual(blockers({5: solid}, {5: bounds(solid)}, 23, None, self.center,
                                      1, bands, 100.), expected)


if __name__ == "__main__":
    unittest.main()
