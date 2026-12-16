"""Geometry-oracle and fixture regressions. No Cargo build or Gallery data needed."""

import json
import math
import unittest

import numpy as np

from bench_check import poses, rotation
from bench_spatial import Loop, mobility, sides, verify_geometry, verify_return
from spatial_cases import narrow_gap, scenes
from stress_spatial import mechanisms, reframe, world_poses


class SpatialFixtures(unittest.TestCase):
    def test_seeds_satisfy_geometry_and_have_two_distinct_roots_per_loop(self):
        for scene in scenes() + scenes(holdout=True):
            with self.subTest(scene=scene["key"]):
                seed = poses(scene["input"]["model"]["entities"])
                self.assertEqual(len(list(sides(scene))), 4 if len(seed) == 6 else 2)
                self.assertEqual(verify_geometry(scene, seed, 0.)[:2], (0., 0.))
                for n in range(2, len(scene["pivots"]), 3):
                    loop = Loop(scene, n)
                    chosen, margin = loop.state(*loop.tips(seed))
                    self.assertGreater(margin, .6)
                    roots = loop.roots(0.)
                    np.testing.assert_allclose(roots[chosen], loop.f, atol=1e-12)
                    self.assertGreater(np.linalg.norm(roots[1]-roots[-1]), .5)
                    if loop.kind == "rssr":
                        # Skew axes exclude both a planar and a spherical 4R.
                        self.assertGreater(abs(np.cross(loop.a, loop.b) @ (loop.q-loop.p)), 1.)

    def test_export_inputs_are_finite_plain_json(self):
        self.assertEqual(scenes(), json.loads(json.dumps(scenes(), allow_nan=False)))

    def test_stress_seeds_round_trip_and_preserve_welds(self):
        rng = np.random.default_rng(20)
        sample = list(mechanisms(19, 8))
        self.assertEqual(sample, list(mechanisms(19, 8)))
        for scene, _, reverse, weld in sample:
            variant, initial = reframe(scene, rng, reverse, weld)
            entities = variant["input"]["model"]["entities"]
            current = world_poses(variant, initial, entities)
            verify_geometry(scene, current, 0.)
            if weld:
                entities[0]["geometry"]["pose"]["translation"]["x"] += 1e-3
                with self.assertRaisesRegex(ValueError, "weld drift"):
                    world_poses(variant, initial, entities)

    def test_instantaneous_mobility_includes_free_rod_spin(self):
        for s in scenes() + scenes(holdout=True) + [narrow_gap()]:
            model = s["input"]["model"]
            initial = poses(model["entities"])
            spins = sum(j["axis"] is None for j in s["pivots"]) // 2
            self.assertEqual(mobility(s, model, initial), spins+1)
            self.assertEqual(mobility(s, model, initial, s["drive"]), spins)

    def test_offset_small_circle_on_the_rocker(self):
        loop = Loop(scenes()[1], 2)
        self.assertGreater(np.linalg.norm(loop.q), .1)
        for t in (0., -.8, .45):
            for f in loop.roots(t).values():
                self.assertAlmostEqual(f @ f, 1.)
                self.assertAlmostEqual(loop.b @ f, loop.b @ loop.f)
                self.assertAlmostEqual(loop.endpoint(t) @ f, loop.e @ loop.f)

    def test_tangent_inside_sweep_with_both_endpoints_reachable(self):
        for group in (scenes(), scenes(holdout=True)):
            for scene in group[1:3]:
                loop = Loop(scene, 2)
                t = loop.boundary()
                self.assertGreater(t, math.radians(scene["safe"][1]))
                self.assertEqual(len(loop.roots(t-1e-6)), 2)
                self.assertFalse(loop.roots(t+1e-6))
                self.assertFalse(loop.roots(math.pi/2))
                self.assertEqual(len(loop.roots(math.pi)), 2)
                self.assertTrue(all(loop.clearance(math.radians(i)) > 0 for i in range(-180, 1)))

    def test_cardan_and_dual_have_both_modes_around_full_turn(self):
        for group in (scenes(), scenes(holdout=True)):
            for scene in (group[0], group[3]):
                for first in range(2, len(scene["pivots"]), 3):
                    loop = Loop(scene, first)
                    for t in range(-360, 361, 10):
                        self.assertEqual(len(loop.roots(math.radians(t))), 2)

    def test_endpoint_and_halfway_checks_miss_a_narrow_interior_gap(self):
        scene = narrow_gap()
        loop = Loop(scene, 2)
        for t in (0., 2.108, 2.166, 2.5, 5.):
            self.assertEqual(len(loop.roots(math.radians(t))), 2)
        witness = math.radians(scene["witness"])
        self.assertFalse(loop.roots(witness))
        first = math.degrees(loop.boundary(witness, math.radians(scene["challenge"])))
        self.assertTrue(2.108 < first < 2.109)

    def test_oracle_detects_false_side_and_fake_margin(self):
        scene = scenes()[0]
        loop = Loop(scene, 2)
        seed = poses(scene["input"]["model"]["entities"])
        side, margin = loop.state(*loop.tips(seed))
        measured = dict(kind=loop.kind, side=side, margin=margin, joints=loop.ids)
        loop.verify(0., seed, side, measured)
        for change in [dict(side=-side), dict(margin=0.), dict(joints=list(reversed(loop.ids)))]:
            with self.assertRaises(ValueError):
                loop.verify(0., seed, side, {**measured, **change})
        with self.assertRaises(ValueError):
            loop.verify(0., seed, -side, {**measured, "side": -side})

    def test_oracle_detects_unmoved_input_and_open_loop(self):
        scene = scenes()[3]
        seed = poses(scene["input"]["model"]["entities"])
        with self.assertRaises(ValueError):
            verify_geometry(scene, seed, .25)
        seed[5][0][1] += .001
        with self.assertRaises(ValueError):
            verify_geometry(scene, seed, 0.)

    def test_free_spin_is_visible_and_does_not_displace_either_ball(self):
        scene = scenes()[2]
        loop = Loop(scene, 2)
        seed = poses(scene["input"]["model"]["entities"])
        axis = loop.f - loop.e
        spin = rotation(.5 * axis / np.linalg.norm(axis))
        rolled = seed.copy()
        rolled[loop.rod] = (loop.e-spin@loop.e, spin)
        verify_geometry(scene, rolled, 0.)
        cm, rad, roll = verify_return([loop], seed, rolled)
        self.assertLess(max(cm, rad), 1e-12)
        self.assertAlmostEqual(roll, .5)
        rolled[loop.rod][0][0] += 1e-3
        with self.assertRaises(ValueError):
            verify_return([loop], seed, rolled)


if __name__ == "__main__":
    unittest.main()
