"""Data-free regressions for the scalar drive sweep and its independent witnesses."""

from copy import deepcopy
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from bench import stroke
from bench_check import rotation
from bench_drives import attempt, inventory, run_driver, targets_for, totals
from bench_tracking import PathChecker, evaluate, verify_block
from fusion_adapter import convert
from loop_reach import cylindrical_branch, cylindrical_loops, cylindrical_sweep_violation
from test_bench import example


def rccr():
    """Crank radius 1, base separation 3. Axial offsets are arbitrary."""
    def joint(i, kind, a, b, origin, axis):
        return dict(id=i, type=kind, a=a, b=b, origin=origin, axis=axis, min=None, max=None)

    r, c = "revolute", "cylindrical"
    joints = [joint(1, r, 1, 2, [0, 0, 2], [0., 0., 1.]),
              joint(2, c, 2, 3, [1, 0, -3], [0., 0., -1.]),
              joint(3, c, 4, 3, [-1, 0, 5], [.8, 0., .6]),
              joint(4, r, 5, 4, [-3, 0, 4], [0., 0., 1.])]
    occurrences = {str(i): dict(id=i, group=1 if i == 5 else i) for i in range(1, 6)}
    return dict(joints=joints, occurrences=occurrences, driver=4)


class Sweep(unittest.TestCase):
    def test_bounded_probe_guard_and_direction(self):
        j = dict(type="revolute", min=-7., max=0.)
        self.assertEqual(targets_for(j, "short", -1, 30., 2.)[0], stroke(j))
        self.assertEqual(targets_for(j, "long", -1, 30., 2.)[0][2], -math.pi / 2)
        self.assertEqual(targets_for(j, "full", -1, 30., 2.),
                         ([0., -3.5, -7., -3.5, 0.], "bound"))
        self.assertEqual(targets_for(j, "short", 1, 30., 2.), (None, "no_travel"))
        guard, source = targets_for(j, "full", 1, 30., 2.)
        self.assertEqual(source, "guard")
        self.assertGreater(guard[-1], 0.)
        j.update(max=None)
        self.assertEqual(targets_for(j, "full", 1, 360., 2.)[0][2], math.tau)
        j.update(type="prismatic")
        self.assertEqual(targets_for(j, "full", 1, 360., 2.),
                         ([0., 1., 2., 1., 0.], "probe"))
        j.update(max=-1.)
        with self.assertRaises(ValueError):
            targets_for(j, "full", 1, 360., 2.)

    def test_fresh_reverse_never_replaces_primary(self):
        with TemporaryDirectory() as root:
            bench = Path(root)
            case = convert("fixture", example())
            (bench / case["id"]).mkdir()
            (bench / case["id"] / "mapping.json").write_text(json.dumps(case))
            summary = dict(counts=dict(active=1), cases=[dict(id=case["id"])])
            (bench / "summary.json").write_text(json.dumps(summary))
            drives, _, no_driver = inventory(bench, [])
            self.assertEqual(no_driver, [])
            self.assertEqual(len(drives), 1)
            with patch("bench_drives.evaluate", side_effect=[
                    dict(status="unverified_stop"), dict(status="passed")]) as replay:
                results = run_driver((*drives[0], ("long",), 360., 10., None, 10.))
            self.assertEqual([call.args[-1][2] for call in replay.call_args_list],
                             [math.pi / 2, -math.pi / 2])
            self.assertEqual(totals(results)["unverified"], 1)
            self.assertEqual(totals(results)["byStatus"], {"unverified_stop": 1})
            self.assertEqual(totals(results)["reverse"], {"passed": 1})
            with self.assertRaises(ValueError):
                inventory(bench, ["missing"])

    def test_active_guard_requires_explicit_rejection(self):
        scene = convert("fixture", example())
        scene["joints"][0]["min"] = 0.
        result = dict(stopped="joint_limit", applied=0., blocking_joint=1)
        status, _ = verify_block(None, None, scene, None, [0., -.01], result, 0., [])
        self.assertEqual(status, "blocked_active")
        result.update(applied=-.01)
        status, _ = verify_block(None, None, scene, None, [0., -.01], result, 0., [])
        self.assertEqual(status, "unverified_stop")
        with patch("bench_drives.evaluate", return_value=dict(status="passed")):
            run = attempt(None, None, scene, [0., -.01], "guard")
            self.assertEqual(run["status"], "evaluation_error")


class Geometry(unittest.TestCase):
    def test_sweep_finds_interior_gap_and_preserves_signed_order(self):
        scene = rccr()
        self.assertIsNone(cylindrical_sweep_violation(scene, 1, 0., math.tau))
        self.assertIsNone(cylindrical_sweep_violation(scene, 4, 0., math.asin(1 / 3)))
        for end in (math.tau, -2 * math.tau):
            self.assertIsNone(cylindrical_sweep_violation(scene, 4, end, end))
            proof = cylindrical_sweep_violation(scene, 4, 0., end)
            self.assertEqual(proof["jointIds"], [4, 3, 2, 1])
            self.assertAlmostEqual(proof["gap"], 2.)
            self.assertGreater(proof["target"] * end, 0.)
        scene["joints"][2]["axis"] = [0., 0., 1.]
        self.assertIsNone(cylindrical_sweep_violation(scene, 4, 0., math.tau))

    def test_offset_line_missing_crank_and_reversed_mounting(self):
        scene = rccr()
        scene["joints"][2]["axis"] = [.6, .8, 0.]
        proof = cylindrical_sweep_violation(scene, 1, 0., math.pi)
        self.assertAlmostEqual(proof["gap"], 1.2)
        scene["joints"][2]["axis"] = [math.cos(.2), math.sin(.2), 0.]
        self.assertIsNone(cylindrical_sweep_violation(scene, 4, 0., .3))
        self.assertIsNotNone(cylindrical_sweep_violation(scene, 4, 0., -.3))
        scene["joints"][-1].update(a=4, b=5)
        self.assertIsNotNone(cylindrical_sweep_violation(scene, 4, 0., .3))

    def test_branch_side_and_margin_follow_geometry(self):
        scene = rccr()
        loop, = cylindrical_loops(scene, 4)
        start = {i: (np.zeros(3), np.eye(3)) for i in range(1, 5)}
        self.assertEqual(cylindrical_branch(loop, start, start, {5: 1}), (1, 1.))
        moved = dict(start)
        moved[2] = (np.zeros(3), rotation([0., 0., 2 * math.pi / 3]))
        side, margin = cylindrical_branch(loop, start, moved, {5: 1})
        self.assertEqual(side, -1)
        self.assertAlmostEqual(margin, .5)

    def test_nonconvergence_is_never_a_geometric_rejection(self):
        result = dict(stopped="not_converged", steps=0, blocking_joint=None)
        args = (None, None, rccr(), None, [0., math.tau], result, 0., [])
        self.assertEqual(verify_block(*args), ("unverified_stop", None))
        result.update(stopped="singular")
        self.assertEqual(verify_block(*args)[0], "blocked_geometry")
        result.update(steps=1)
        self.assertEqual(verify_block(*args), ("unverified_stop", None))

    def test_unwrapped_limits_and_dof(self):
        scene = convert("fixture", example())
        scene["joints"][0].update(min=0., max=math.tau)
        checker = PathChecker(scene)
        self.assertEqual(checker.dof_at(checker.start), checker.mobility(1))
        for step in range(74):
            q = math.radians(step * 5)
            pose = dict(checker.start)
            pose[2] = (np.array([2 + math.cos(q), math.sin(q), 0.]), rotation([0., 0., q]))
            linear, angular, hits = checker.step(pose, q)
            self.assertLess(max(linear, angular), 1e-12)
            self.assertEqual(hits, [1] if q > math.tau else [])
        with self.assertRaises(ValueError):
            checker.check_phases(dict(phases=[dict(constraint_id=1, value=math.radians(5))]))
        checker = PathChecker(scene)
        self.assertGreater(checker.step(checker.start, math.tau)[1], 6.)

    def test_passive_proof_probes_only_past_last_applied_pose(self):
        scene = convert("fixture", example())
        # A parallel passive copy of the active hinge starts at its upper limit.
        scene["joints"].append(dict(scene["joints"][0], id=24, max=0.))
        checker = PathChecker(scene)
        raw = scene["rawModel"]["entities"]
        stats = dict(rigid_groups=2, solved_components=1, reused_components=0,
                     components=1, affected_components=[1], affected_entities=[1, 2, 3])
        before = dict(entities=raw, stats=stats, outcome="converged", dof_remaining=0)
        result = dict(stopped="joint_limit", blocking_joint=24, applied=0., report=before)
        probe = math.radians(.001)
        after = deepcopy(before)
        for entity, radius in zip(after["entities"][1:], [1., 3.]):
            pose = entity["geometry"]["pose"]
            pose["translation"].update(x=2 + radius * math.cos(probe), y=radius * math.sin(probe))
            pose["rotation"]["vector"] = [0., 0., probe]
        control = [dict(result=dict(report=before)), dict(result=dict(reached=True, report=after),
                                                          frames=[{}])]
        with patch("bench_tracking.trace", return_value=control) as replay:
            status, proof = verify_block(None, None, scene, checker, [0., math.pi], result, 0., [0.])
        self.assertEqual(replay.call_args.args[-1], [0., probe])
        self.assertIsNone(replay.call_args.args[-2]["joints"][1]["max"])
        self.assertEqual(scene["joints"][1]["max"], 0.)
        self.assertEqual(status, "blocked_limit")
        self.assertAlmostEqual(proof["phaseRad"], probe)
        self.assertEqual(proof["joint"], 24)

        # Removing one limit alone exposes a second, simultaneous blocker.
        scene["joints"].append(dict(scene["joints"][1], id=25))
        second = [control[0], dict(result=dict(reached=False, stopped="joint_limit",
                                               blocking_joint=25, applied=0.))]
        with patch("bench_tracking.trace", side_effect=[second, control]):
            status, proof = verify_block(None, None, scene, PathChecker(scene), [0., math.pi],
                                         result, 0., [0.])
        self.assertEqual(status, "blocked_limit")
        self.assertEqual(proof["blockingJoints"], [24, 25])
        with patch("bench_tracking.trace", return_value=control):
            status, proof = verify_block(None, None, scene, PathChecker(scene), [0., math.pi],
                                         result, 0., [0.])
        self.assertEqual(status, "unverified_stop")

    def test_corrupted_intermediate_dof_fails_the_stroke(self):
        scene = convert("fixture", example())
        stats = dict(rigid_groups=2, solved_components=1, reused_components=0,
                     components=1, affected_components=[1], affected_entities=[1, 2, 3])
        report = dict(entities=scene["rawModel"]["entities"], stats=stats,
                      outcome="converged", dof_remaining=0)
        frame = dict(report=report, applied=0., branches=[])
        result = dict(requested=0., applied=0., steps=2, reached=True, stopped=None,
                      max_rotation=0., blocking_joint=None, report=report)
        bad = dict(frame, report=dict(report, dof_remaining=1))
        with patch("bench_tracking.trace", return_value=[dict(result=result, frames=[bad, frame])]):
            with self.assertRaisesRegex(ValueError, "DOF mismatch"):
                evaluate(None, None, scene, [0.])


if __name__ == "__main__":
    unittest.main()
