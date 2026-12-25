"""Packaging tests on synthetic records only. Run via python scripts/fusion360/test_dataset.py."""

import json
from pathlib import Path
import tempfile
import unittest

from dataset import mark_duplicates, package, sha
from test_bench import example


class Package(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def build(self, source, sample="1_a"):
        data = json.dumps(source).encode()
        path = self.root / "volumes/00" / sample / "assembly.json"
        path.parent.mkdir(parents=True)
        path.write_bytes(data)
        return package((self.root / "volumes", self.root / "out", "00", sample, sha(data)))

    def limited(self, kind, field, axis, lo, hi):
        source = example()
        source["joints"]["j"]["joint_motion"] = {
            "joint_type": kind + "JointType", **axis,
            field: dict(minimum_value=lo, maximum_value=hi,
                        is_minimum_value_enabled=True, is_maximum_value_enabled=True)}
        return source

    def test_motion_problem_and_metadata(self):
        source = example()
        source["joints"]["j"]["name"] = "Private label"
        row = self.build(source)
        self.assertEqual((row["suite"], row["dof"], row["loops"], row["bodies"], row["groups"]),
                         ("motion", 1, 0, 3, 2))
        payload = (self.root / "out" / row["path"]).read_bytes()
        self.assertEqual((len(payload), sha(payload)), (row["bytes"], row["sha256"]))
        model = json.loads(payload)
        self.assertEqual(set(model), {"model", "welds", "limits"})
        self.assertEqual(len(model["model"]["entities"]), 3)
        self.assertEqual(model["welds"], [[2, 3]])
        text = (self.root / "out" / row["path"]).with_name("meta.json").read_text(encoding="utf-8")
        self.assertNotIn("Private label", text + payload.decode())
        self.assertEqual(json.loads(text)["joints"][0]["coordinates"], ["rotation"])

    def test_suites_without_motion(self):
        rigid = example()
        rigid["joints"] = {}
        self.assertEqual(self.build(rigid, "1_a")["suite"], "rigid")
        empty = dict(rigid, as_built_joints={})
        row = self.build(empty, "2_b")
        self.assertEqual((row["suite"], row["reason"], row["path"]), ("excluded", "no_joints", None))

    def test_limits_outside_the_snapshot_or_unmapped(self):
        slide = dict(slide_direction="ZAxisJointDirection")
        self.assertEqual(self.build(self.limited("Slider", "slide_limits", slide, 1., 2.), "1_a")["suite"],
                         "limit_reject")
        ball = self.limited("Ball", "pitch_limits", {}, 0., 1.)
        row = self.build(ball, "2_b")
        self.assertEqual((row["suite"], row["reason"]), ("excluded", "unmapped_limits"))

    def test_changed_source_and_duplicates(self):
        with self.assertRaisesRegex(ValueError, "verified inventory"):
            self.build(example(), "1_a")
            package((self.root / "volumes", self.root / "other", "00", "1_a", "0" * 64))
        rows = [dict(id=i, sha256=h) for i, h in [("a", "x"), ("b", "y"), ("c", "x"), ("d", None), ("e", None)]]
        mark_duplicates(rows)
        self.assertEqual([r["duplicateOf"] for r in rows], [None, None, "a", None, None])


if __name__ == "__main__":
    unittest.main()
