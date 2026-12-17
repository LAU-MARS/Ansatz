"""Independent geometry, stop-proof and inventory checks on synthetic inputs."""

import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from bench import save
from bench_volumes import summarize
from check_p0 import validate_run
from bench_check import Checker, rotation
from bench_coordinates import cylinder_proof, evaluate
from bench_tracking import tracking_input
from fusion_adapter import convert
from test_bench import example
from test_drives import rccr


def scene(kind):
    data = example()
    data["joints"]["j"]["joint_motion"] = {"joint_type": kind + "JointType"}
    return convert("fixture", data)


class Coordinates(unittest.TestCase):
    def test_smoke_summary_counts_each_verified_sample_once(self):
        sample = dict(types=dict(Ball=1), sha256="x")
        source = dict(sha256="archive", samples={"ball": sample,
                      "empty": dict(types={}, sha256="y"), "base": dict(types={"Rigid": 1}, sha256="z")})
        inventory = dict(verified={"01": source, "02": source}, pending=[3], failed=[])
        case = dict(id="ball", sourceSha256="x", status="return_drift")
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for number in inventory["verified"]:
                save(folder / f"{number}.json", dict(volume=number, archiveSha256="archive",
                                                    solverSha256="one", cases=[case]))
            self.assertEqual(summarize(inventory, folder, "one")["counts"], {"return_drift": 1})
            self.assertEqual(len(summarize(inventory, folder, "one")["exceptions"]), 1)
            self.assertEqual(summarize(inventory, folder, "two")["untested"], ["01", "02"])
            save(folder / "02.json", dict(volume="02", archiveSha256="archive",
                                         solverSha256="one", cases=[]))
            with self.assertRaisesRegex(ValueError, "inconsistent volume"):
                summarize(inventory, folder, "one")

    def test_inventory_and_dof(self):
        for kind, axes in [("Cylindrical", ["rotation", "slide"]), ("Planar", ["u", "v", "rotation"]),
                           ("Ball", ["rx", "ry", "rz"])]:
            mapped = scene(kind)
            self.assertIsNone(mapped["driver"])
            self.assertEqual(mapped["coordinateDriver"], dict(id=1, coordinate=axes[0]))
            self.assertEqual(mapped["joints"][0]["coordinates"], axes)
            check = Checker(mapped)
            self.assertEqual(check.mobility(), len(axes))
            for axis in axes:
                self.assertEqual(check.mobility(1, axis), len(axes)-1)

    def test_unmapped_bounds_are_not_silently_discarded(self):
        source = example()
        motion = dict(joint_type="CylindricalJointType",
                      slide_limits=dict(minimum_value=-6., is_minimum_value_enabled=True))
        source["joints"]["j"]["joint_motion"] = motion
        mapped = convert("bounded_fixture", source)
        self.assertEqual(mapped["joints"][0]["unmappedLimits"]["slide_limits"], motion["slide_limits"])
        with self.assertRaisesRegex(ValueError, "unmapped source travel limits"):
            tracking_input(mapped)

    def test_gate_rejects_shortened_probes_and_unproven_stops(self):
        joint = dict(id=2, coordinates=["slide"])
        row = dict(id="fixture", driver=2, coordinate="slide", profile="full", target=10.,
                   steps=20, status="passed", drift=0., maxStepDeg=0., maxError=0.)
        validate_run(row, row, joint, 1, True)
        with self.assertRaises(ValueError):
            validate_run(dict(row, target=.1), row, joint, 1, True)
        with self.assertRaises(ValueError):
            validate_run(row, dict(row, drift=0.01), joint, 1, True)
        with self.assertRaises(ValueError):
            validate_run(row, dict(row, status="unverified_stop"), joint, 1, True)

    def test_signed_planar_components(self):
        check = Checker(scene("Planar"))
        current = dict(check.start)
        current[2] = (np.array([2., 1., 0.]), np.eye(3))
        for axis, expected in [("u", 1.), ("v", 1.), ("rotation", 0.)]:
            linear, angular, hits = check.verify(current, 1, expected, axis)
            self.assertLess(max(linear, angular), 1e-12)
            self.assertFalse(hits)
            self.assertGreater(max(check.verify(current, 1, expected + .3, axis)[:2]), .29)

    def test_ball_swing_twist_at_mixed_pose(self):
        check = Checker(scene("Ball"))
        current = dict(check.start)
        current[2] = (current[2][0], rotation([0., .5, 0.]) @ rotation([-.4, 0., 0.]))
        self.assertAlmostEqual(check.measure(current, 1, "rx"), -.4)
        self.assertAlmostEqual(check.measure(current, 1, "ry"), .5)
        self.assertGreater(check.measure(current, 1, "rz"), 0.)

    def test_zero_step_must_be_justified(self):
        mapped = scene("Cylindrical")
        report = dict(entities=mapped["rawModel"]["entities"])
        result = dict(report=report, steps=0, reached=False, stopped="singular",
                      applied=0., requested=7., coordinate="slide", blocking_joint=None)
        with patch("bench_coordinates.trace", return_value=[dict(result=result, frames=[])]):
            run = evaluate(None, None, mapped, 1, "slide", 7., Checker(mapped), 1)
            self.assertEqual(run["status"], "unverified_stop")

    def test_invariant_requires_perpendicular_guide(self):
        data = rccr()
        data.update(model=dict(entities=[]), grounded=[1], references=[], context=[])
        tilted = Checker(data)
        self.assertIsNone(cylinder_proof(tilted, 2, "slide", 2.))
        data["joints"][2]["axis"] = [1., 0., 0.]
        normal = Checker(data)
        self.assertEqual(cylinder_proof(normal, 2, "slide", 2.)["kind"], "invariant")
        self.assertEqual(cylinder_proof(normal, 3, "rotation", .3)["kind"], "invariant")
        self.assertEqual(cylinder_proof(normal, 3, "slide", 1.)["kind"], "triangle")
        self.assertIsNone(cylinder_proof(normal, 3, "slide", -1.))
        # The target is reachable on the other side of a forbidden interval.
        self.assertEqual(cylinder_proof(normal, 3, "slide", -7.)["kind"], "triangle")


if __name__ == "__main__":
    unittest.main()
