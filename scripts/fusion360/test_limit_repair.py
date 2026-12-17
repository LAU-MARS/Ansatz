"""Synthetic checks for the Fusion scalar-limit perturbation gate."""

from copy import deepcopy
import json
import math
import subprocess
import unittest
from unittest.mock import patch

from bench_check import Checker, distance, poses
from bench_limit_repair import local_dof, perturb, snapshot, verify
from fusion_adapter import convert
from test_bench import example


class Repair(unittest.TestCase):
    def setUp(self):
        self.scene = convert("fixture", example())
        self.scene["joints"][0].update(min=-.1, max=0.)
        self.c = Checker(self.scene)
        self.raw = poses(self.scene["rawModel"]["entities"])

    def report(self, angle=0.):
        entities = deepcopy(self.scene["rawModel"]["entities"])
        for body in entities[1:]:
            pose = body["geometry"]["pose"]
            length = pose["translation"]["x"] - 2.
            pose["translation"].update(x=2. + length * math.cos(angle), y=length * math.sin(angle))
            pose["rotation"]["vector"][2] = angle
        stats = dict(rigid_groups=2, components=1, solved_components=1, reused_components=0,
                     affected_components=[0], affected_entities=[2, 3], iterations=2)
        joint = dict(constraint_id=1, joint_kind="revolute", value=angle)
        return dict(outcome="converged", max_residual=0., dof_remaining=1, stats=stats,
                    entities=entities, joints=[joint])

    def test_perturb_whole_group_without_changing_exported_source(self):
        changed = poses(perturb(self.scene["rawModel"], self.c, 2)["entities"])
        self.assertAlmostEqual(distance(self.raw, changed)[0], .1)
        self.assertEqual(distance(self.raw, poses(self.scene["rawModel"]["entities"])), (0., 0.))
        self.assertEqual(distance({1: self.raw[1]}, changed), (0., 0.))
        self.assertAlmostEqual(changed[3][0][0] - changed[2][0][0], 2.)
        self.assertAlmostEqual(changed[2][0][1], -.04)
        with self.assertRaisesRegex(ValueError, "displaced"):
            perturb(self.scene["rawModel"], self.c, 1)

    def test_equality_mobility_must_be_restored_without_hidden_drives(self):
        self.scene["joints"][0].update(min=0., max=0.)
        self.assertEqual(local_dof(self.c, self.c.start), 1)
        self.assertEqual(local_dof(self.c, self.c.start, include_locks=True), 0)
        result = dict(self.report(), dof_with_locks=0)
        checked = verify(self.scene, self.c, self.raw, result, 1, False)
        self.assertEqual(checked["dof"], 1)
        self.assertEqual(checked["dofWithLocks"], 0)
        with self.assertRaisesRegex(ValueError, "zero-width"):
            verify(self.scene, self.c, self.raw, self.report(), 1, False)
        with self.assertRaisesRegex(ValueError, "DOF changed"):
            verify(self.scene, self.c, self.raw, dict(result, dof_remaining=0), 1, False)
        with self.assertRaisesRegex(ValueError, "cleanly"):
            verify(self.scene, self.c, self.raw, dict(result, coordinates=[{}]), 1, False)

    def test_flexible_repair_can_move_but_must_respect_limits_and_reported_state(self):
        legal = self.report(-.06)
        verify(self.scene, self.c, self.raw, legal, 1, False)
        with self.assertRaisesRegex(ValueError, "initial placement"):
            verify(self.scene, self.c, self.raw, legal, 1, True)
        with self.assertRaisesRegex(ValueError, "limits failed"):
            verify(self.scene, self.c, self.raw, self.report(.06), 1, False)
        legal["joints"][0]["value"] = 0.
        with self.assertRaisesRegex(ValueError, "coordinate"):
            verify(self.scene, self.c, self.raw, legal, 1, False)

    def test_invalid_start_requires_explicit_travel_error(self):
        invalid = dict(kind="invalid_model", message="Initial pose outside joint travel.")
        error = subprocess.CompletedProcess([], 2, b"", json.dumps(invalid).encode())
        with patch("bench_limit_repair.subprocess.run", return_value=error) as invoke:
            self.assertEqual(snapshot("solver", {}, 5., True), invalid)
            self.assertEqual(invoke.call_args.args[0], ["solver", "track", "--snapshot"])
            error.stderr = json.dumps(dict(invalid, message="wrong model")).encode()
            with self.assertRaisesRegex(ValueError, "unexpected refusal"):
                snapshot("solver", {}, 5., True)
            error.returncode = 0
            with self.assertRaisesRegex(ValueError, "accepted"):
                snapshot("solver", {}, 5., True)


if __name__ == "__main__":
    unittest.main()
