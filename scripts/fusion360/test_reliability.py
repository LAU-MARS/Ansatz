"""Synthetic protections for the local Fusion full-audit replay."""

from copy import deepcopy
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from bench_check import Checker, direction, rotation
from bench_coordinates import evaluate
from bench_reliability import census, checked, key, sha, stroke, totals, validate_stroke
from compare_reliability import compare, summarize
from fusion_adapter import convert
from rebuild_reliability import LABELS, directions, grades, limit_input
from review_motion_dof import dofs, inspect, twist_gradient
from test_bench import example
from test_coordinates import scene


class Rebuild(unittest.TestCase):
    def test_baseline_metadata_without_gallery_data(self):
        rows = grades()
        self.assertEqual(len(rows), 1111)
        self.assertEqual(len({r["id"] for r in rows}), 1111)
        self.assertEqual({r["volume"] for r in rows}, {f"{i:02d}" for i in range(11)})
        self.assertEqual(sum(r["cycle"] != "-" for r in rows), 15)
        self.assertEqual(sum(r["limits"].startswith("!") for r in rows), 10)
        self.assertEqual(sum(r["limits"][0].isdigit() for r in rows), 89)
        probes = [r["grades"] for r in rows if r["grades"] != "-"]
        self.assertEqual(len(probes), 1101)
        self.assertTrue(all(len(g) % 4 == 0 for g in probes))
        combined = "".join(probes)
        self.assertEqual(len(combined), 24984)
        self.assertEqual(set(combined), LABELS.keys())
        self.assertEqual(combined.count("d"), 994)

    def test_coordinate_id_profile_and_sign_order(self):
        mapping = scene("Cylindrical")
        row = dict(id="fixture", volume="00", grades="dd..agkt")
        cases = directions(row, mapping, Checker(mapping))
        self.assertEqual([(r["coordinate"], r["profile"], r["sign"]) for r in cases],
                         [(axis, profile, sign) for axis in ("rotation", "slide")
                          for profile in ("short", "long") for sign in (-1, 1)])
        self.assertEqual([r["target"] for r in cases[4:]], [-.1, .1, -1., 1.])
        self.assertEqual(cases[-1]["grade"], "timeout")
        with self.assertRaisesRegex(ValueError, "coordinate count"):
            directions(dict(row, grades="dd.."), mapping, Checker(mapping))

    def test_bounds_remain_distinct_from_source_violations(self):
        mapping = convert("fixture", example())
        mapping["joints"][0].update(min=-.1, max=0.)
        row = dict(id="fixture", volume="00", grades="....", limits="1")
        snapshot, limits = limit_input(row, mapping, Checker(mapping))
        self.assertEqual(snapshot["displaced"], 2)
        self.assertEqual(snapshot["snapshot"]["hits"], [])
        self.assertEqual(limits["hit"], [1])
        with self.assertRaisesRegex(ValueError, "population"):
            limit_input(dict(row, limits="-"), mapping, Checker(mapping))
        mapping["joints"][0]["max"] = -.01
        with self.assertRaisesRegex(ValueError, "evidence"):
            limit_input(row, mapping, Checker(mapping))
        snapshot, limits = limit_input(dict(row, grades="-", limits="!1"), mapping, Checker(mapping))
        self.assertEqual(snapshot["snapshot"]["hits"], [1])
        self.assertIsNone(limits)


class Replay(unittest.TestCase):
    def test_frozen_directions_are_distinct_and_cannot_be_shortened(self):
        mapping = convert("fixture", example())
        row = dict(id="fixture", driver=1, coordinate=None, profile="long", cycles=2,
                   sign=-1, endpoint="probe", target=-math.pi/2, type="revolute")
        validate_stroke(row, mapping)
        self.assertEqual(stroke(row), [0.] + [-math.pi/4, -math.pi/2, -math.pi/4, 0.] * 2)
        for change in [dict(sign=1), dict(profile="short"), dict(coordinate="slide")]:
            self.assertNotEqual(key(row), key(dict(row, **change)))
        for change in [dict(target=-.001), dict(sign=1), dict(endpoint="guard")]:
            with self.assertRaises(ValueError):
                validate_stroke(dict(row, **change), mapping)

    def test_zero_bound_is_checked_by_nonzero_overtravel(self):
        mapping = convert("fixture", example())
        mapping["joints"][0]["max"] = 0.
        row = dict(id="fixture", driver=1, coordinate=None, profile="long", cycles=1,
                   sign=1, endpoint="guard", target=math.radians(.001), type="revolute")
        validate_stroke(row, mapping)
        self.assertEqual(stroke(row), [0., math.radians(.001)])
        with self.assertRaises(ValueError):
            stroke(dict(row, cycles=2))
        with self.assertRaises(ValueError):
            validate_stroke(dict(row, target=0.), mapping)

    def test_manifest_and_mapping_digests_are_mandatory(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            p = folder / "manifest.json"
            p.write_bytes(b"{}")
            self.assertEqual(checked(p, sha(b"{}")), b"{}")
            with self.assertRaisesRegex(ValueError, "changed"):
                census(folder, "all")
            with self.assertRaisesRegex(ValueError, "changed"):
                checked(p, sha(b"old"))

    def test_rejection_is_not_a_drift_fix_or_reaching_the_requested_target(self):
        report = totals([dict(id="one", status="blocked_limit", baseline="return_drift"),
                         dict(id="one", status="blocked_limit", baseline="passed"),
                         dict(id="two", status="passed", baseline="return_drift"),
                         dict(id="two", status="timeout", baseline="return_drift")])
        self.assertEqual(report["driftResolved"], 1)
        self.assertEqual(report["regressions"], 1)
        self.assertEqual(report["unverified"], 1)
        self.assertEqual(report["assemblies"], 2)


class Diagnostics(unittest.TestCase):
    def test_alternative_is_a_separate_request_at_the_same_stroke(self):
        query = dict(volume="03", id="fixture", profile="short", sign=1, target=.1, endpoint="probe",
                     type="revolute", topology="loop", coordinate=None, cycles=1, driver=3,
                     status="unverified_stop", ms=1., stopped="singular")
        hint = dict(joint_id=3, instantaneous_only=True, rank_without_drive=17, rank_with_drive=17,
                    dof_without_drive=1, dof_with_drive=1, alternative_joint=4, rank_with_alternative=18)
        control = dict(query, driver=4, status="passed", stopped=None)
        before = {key(query): query, key(control): control}
        after = {**before, key(query): dict(query, driveProbe=hint)}
        rows = compare(before, after)
        self.assertEqual(rows[0]["afterFamily"], "unresolved")
        self.assertEqual(rows[0]["altPositive"], "passed")
        self.assertIsNone(rows[0]["altNegative"])
        self.assertEqual(summarize(rows)["localEvidence"], dict(
            probes=1, independent=0, suggested=1, alternateMotionInFreshSession=1))
        hint["rank_with_alternative"] = 17
        with self.assertRaisesRegex(ValueError, "rank evidence"):
            compare(before, after)

    def test_motion_and_verified_limit_changes_are_separate(self):
        probe = dict(volume="00", id="fixture", profile="short", sign=1, target=.1, endpoint="probe",
                     type="cylindrical", topology="loop", coordinate="slide", cycles=1)
        before, after = {}, {}
        for d, (old, new) in enumerate([("passed", "blocked_limit"), ("return_drift", "passed"),
                                        ("passed", "passed"), ("unverified_stop", "blocked_active")]):
            row = dict(probe, driver=d+1)
            before[key(row)] = dict(row, status=old, ms=10.)
            after[key(row)] = dict(row, status=new, ms=20.+d)
        rows = compare(before, after)
        self.assertEqual(rows[0]["driver"], "1.slide")
        self.assertEqual(rows[0]["afterFamily"], "travel_limit")
        counts = summarize(rows)
        self.assertEqual(counts["changes"], dict(lost_motion=1, gained_motion=1, stable_motion=1,
                                                 gained_verification=1))
        self.assertEqual(counts["lostTo"], dict(blocked_limit=1))
        self.assertEqual(counts["elapsedMs"]["stableAfter"]["p99"], 22.)
        self.assertEqual(counts["elapsedMs"]["after"]["p99"], 23.)
        after.popitem()
        with self.assertRaisesRegex(ValueError, "direction sets"):
            compare(before, after)

    def test_instantaneous_planar_rank_changes_at_dead_center(self):
        # A crank pivoted at p is also constrained to a plane. Its projected
        # coordinate is stationary at zero angle but has full rank at 90°.
        c = Checker(scene("Planar"))
        j, a, b, n, p = c.joints[0]
        u = direction(n, "u")
        c.joints = [(j, a, b, n, p + u), (dict(j, id=2, type="revolute"), a, b, n, p)]
        self.assertEqual(c.mobility(1, "u"), 1)
        self.assertEqual(dofs(c, c.start, 1, "u"), (1, 1, 1))
        r = rotation(n * math.pi/2)
        current = dict(c.start)
        current[b] = p + r @ (c.start[b][0] - p), r
        self.assertAlmostEqual(c.measure(current, 1, "u"), -1.)
        self.assertEqual(dofs(c, current, 1, "u"), (0, 0, 0))

    def test_twist_derivative_at_mixed_spherical_rotation(self):
        c = Checker(scene("Ball"))
        _, a, b, axis, _ = c.joints[0]
        ra = rotation([.3, .2, -.4])
        rb = rotation([-.1, .4, .7])
        g = twist_gradient(ra, rb, direction(axis, "ry"))

        def measure(w):
            return c.measure({a: (None, ra), b: (None, rotation(w) @ rb)}, 1, "ry")

        h = 1e-6
        derivative = [(measure(w*h) - measure(-w*h))/(2*h) for w in np.eye(3)]
        np.testing.assert_allclose(g, derivative, atol=1e-9, rtol=0.)


class NamedCycles(unittest.TestCase):
    def setUp(self):
        self.mapping = scene("Cylindrical")
        self.c = Checker(self.mapping)

    def frame(self, value, slide=0.):
        # Rotate the assembly about its z-axis at x=2. A slide along z
        # causes legitimate, undriven drift while preserving every weld.
        entities = deepcopy(self.mapping["rawModel"]["entities"])
        for ent in entities[1:]:
            pose = ent["geometry"]["pose"]
            radius = pose["translation"]["x"] - 2.
            pose["translation"].update(x=2. + radius*math.cos(value),
                                       y=radius*math.sin(value), z=slide)
            pose["rotation"]["vector"][2] = value
        stats = dict(rigid_groups=2, components=1, solved_components=1, reused_components=0,
                     affected_components=[1], affected_entities=[2, 3])
        coord = dict(joint_id=1, coordinate="rotation", target=value, value=value)
        report = dict(entities=entities, coordinates=[coord], outcome="converged",
                      dof_remaining=1, stats=stats)
        result = dict(requested=value, applied=value, coordinate="rotation",
                      reached=True, steps=1, stopped=None, report=report, blocking_joint=None)
        return dict(result=result, frames=[dict(applied=value, report=report)])

    def test_validate_intermediate_returns_in_one_session(self):
        paths = [self.frame(.05), self.frame(0., .001), self.frame(.05), self.frame(0.)]
        with patch("bench_coordinates.trace", return_value=paths) as trace:
            result = evaluate(None, None, self.mapping, 1, "rotation", .05,
                              self.c, 1, repetitions=2)
        trace.assert_called_once()
        self.assertEqual(trace.call_args.args[-1], [.05, 0., .05, 0.])
        self.assertEqual(result["status"], "return_drift")
        self.assertAlmostEqual(result["peakReturnCm"], .001)

    def test_review_checks_every_frame_and_keeps_original_grade(self):
        row = dict(driver=1, coordinate="rotation", endpoint="probe", cycles=1,
                   target=.05, status="dof_mismatch")
        paths = [self.frame(.05), self.frame(0.)]
        paths[0]["frames"][0]["report"]["dof_remaining"] = 2
        result = inspect(self.mapping, row, paths)
        self.assertEqual(len(result["frames"]), 2)
        self.assertEqual(result["dynamicMismatches"], 1)
        self.assertEqual(result["originalMismatches"], 1)
        self.assertEqual(row["status"], "dof_mismatch")
        with self.assertRaisesRegex(ValueError, "no accepted frames"):
            inspect(self.mapping, row, [])

    def test_zero_frame_rejection_tolerates_only_measured_roundoff(self):
        r = self.frame(0.)["result"]
        r.update(applied=8.9e-16, requested=.05, reached=False, steps=0, stopped="not_converged")
        with patch("bench_coordinates.trace", return_value=[dict(result=r, frames=[])]):
            run = evaluate(None, None, self.mapping, 1, "rotation", .05, self.c, 1)
            self.assertEqual(run["status"], "unverified_stop")
            r["applied"] = .001
            with self.assertRaisesRegex(ValueError, "initial coordinate"):
                evaluate(None, None, self.mapping, 1, "rotation", .05, self.c, 1)
            r["applied"] = 0.
            r["report"]["entities"].pop()
            with self.assertRaisesRegex(ValueError, "assembly"):
                evaluate(None, None, self.mapping, 1, "rotation", .05, self.c, 1)

    def test_frame_identity_is_still_exact_after_first_step(self):
        path = self.frame(.05)
        path["frames"][0]["applied"] += -1e-15
        path["frames"][0]["report"]["coordinates"][0]["target"] = path["frames"][0]["applied"]
        with patch("bench_coordinates.trace", return_value=[path]):
            with self.assertRaisesRegex(ValueError, "last accepted frame"):
                evaluate(None, None, self.mapping, 1, "rotation", .05, self.c, 1)


if __name__ == "__main__":
    unittest.main()
