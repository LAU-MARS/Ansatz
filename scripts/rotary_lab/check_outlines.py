"""Audit the four rendered profile pairs with an independent polygon engine.

Requires Shapely 2.x and the release CLI. No Rust geometry helpers are loaded.
Only active solid outlines are checked. Decorative features are excluded.
"""

import json
import math
from pathlib import Path
import subprocess
import sys

from shapely.affinity import affine_transform
from shapely.geometry import Point, Polygon

HERE = Path(__file__).resolve().parent
CLI = HERE.parents[1] / "target/release" / ("ansatz-cli.exe" if sys.platform == "win32" else "ansatz-cli")


def check(name):
    data = (HERE / f"{name}.json").read_bytes()
    spec = subprocess.check_output([CLI, "rotary", "--geometry"], input=data, timeout=30)
    shapes = json.loads(spec)["parts"]
    polygons = [Polygon(part["outline"]) for part in shapes]
    assert all(p.is_valid and p.exterior.is_ccw for p in polygons), name
    angles = [i * math.pi / 72 for i in range(145)]
    if name in ("gears", "reducer"):
        angles += angles[-2::-1]
    if name == "ratchet":
        angles.append(-1.)
    if name == "reducer":
        angles = [6 * q for q in angles]
    args = [arg for angle in angles for arg in ("--target", str(angle))]
    result = subprocess.run([CLI, "rotary", *args], input=data, capture_output=True, timeout=30)
    assert result.returncode == int(name == "ratchet"), result.stderr
    reports = result.stdout.splitlines()
    assert len(reports) == len(angles)
    overlap = error = 0.
    for line in reports:
        report = json.loads(line)
        poses = {pose["body"]: pose for pose in report["poses"]}
        world = {}
        for part, polygon in zip(shapes, polygons):
            pose = poses[part["body"]]
            c, s = math.cos(pose["angle"]), math.sin(pose["angle"])
            world[part["id"]] = affine_transform(polygon, [c, -s, s, c, *pose["center"]])
        for a, b in zip(shapes[::2], shapes[1::2]):
            area = world[a["id"]].intersection(world[b["id"]]).area
            overlap = max(overlap, area)
            assert area < 1e-8, (name, report["applied"], a["id"], b["id"], area)
        for contact in report["contacts"]:
            witness = Point(contact["point"][:2])
            for index in contact["pair"]:
                distance = witness.distance(world[index].boundary)
                error = max(error, distance)
                # Chordal deviation of the rendering outline from the analytic surface.
                assert distance < 0.002, (name, report["applied"], index, distance)
    print(f"{name}: {len(angles)} poses, max overlap {overlap:.4g} mm^2, max outline error {error:.4g} mm")


if __name__ == "__main__":
    for fixture in ("cam", "gears", "ratchet", "reducer"):
        check(fixture)
