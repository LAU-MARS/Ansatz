"""Fusion Gallery 53060_44095911. Distances are cm, revolute drives are radians."""

import json
import math
from pathlib import Path


def _xyz(point):
    return [point[k] for k in "xyz"]


def _vector(values):
    return dict(zip("xyz", values))


def make(folder: Path) -> dict:
    source = json.loads((folder / "assembly.json").read_bytes())
    joint, = source["joints"].values()
    motion = joint["joint_motion"]
    limits = motion["rotation_limits"]
    lo, hi = limits["minimum_value"], limits["maximum_value"]
    if not (motion["joint_type"] == "RevoluteJointType"
            and motion["rotation_axis"] == "ZAxisJointDirection"
            and joint["is_flipped"] and joint["offset"]["value"] == joint["angle"]["value"] == 0
            and limits["is_minimum_value_enabled"] and limits["is_maximum_value_enabled"]
            and (lo, hi) == (0, math.pi / 2)):
        raise ValueError("Expected Rev1 with the original 0–90 degree limits")

    # The grounded frame is occurrence_two. Flip its +Z to match the panel's
    # -Z because Ansatz requires codirected axes. Both zero references are +X.
    panel = joint["geometry_or_origin_one"]
    frame = joint["geometry_or_origin_two"]
    pivot = _xyz(panel["entity_one"]["point_on_entity"])
    axis = _xyz(panel["primary_axis_vector"])
    reference = _xyz(panel["secondary_axis_vector"])
    if not (math.dist(axis, [0, 0, -1]) < 1e-12
            and math.dist(_xyz(frame["primary_axis_vector"]), [0, 0, 1]) < 1e-12
            and math.dist(reference, _xyz(frame["secondary_axis_vector"])) < 1e-12
            and all(math.dist(pivot, _xyz(g["origin"])) < 1e-10 for g in (frame, panel))):
        raise ValueError("Unexpected hinge geometry")
    axis = [0, 0, -1]
    parts, vertices, entities = [], [], []
    for eid, side, name, color in ((1, "two", "门框", "#a6b6c4"), (2, "one", "门板", "#16877e")):
        occurrence = source["occurrences"][joint["occurrence_" + side]]
        t = occurrence["transform"]
        # Both occurrences are at identity to Fusion export precision.
        if (occurrence["is_grounded"] != (eid == 1) or math.hypot(*_xyz(t["origin"])) > 1e-10
                or any(math.dist(_xyz(t[k + "_axis"]), [int(k == c) for c in "xyz"]) > 1e-12
                       for k in "xyz")):
            raise ValueError(f"Unexpected placement of {name}")
        body, = occurrence["bodies"]
        obj = source["bodies"][body]["obj"]
        if obj != body + ".obj" or Path(obj).name != obj:
            raise ValueError("Unexpected body filename")
        lines = (folder / obj).read_text(encoding="utf-8").splitlines()
        vertices.append([list(map(float, line.split()[1:4])) for line in lines if line.startswith("v ")])
        parts.append(dict(entity=eid, obj=obj, name=name, color=color))
        pose = {"translation": _vector([0, 0, 0]), "rotation": {"vector": [0, 0, 0]}}
        entities.append({"id": eid, "geometry": {"type": "rigid3", "pose": pose}})
    hinge = {"origin": _vector(pivot), "direction": _vector(axis)}
    drive = dict(type="revolute", a=1, b=2, a_axis=hinge, b_axis=hinge,
                 a_ref=_vector(reference), b_ref=_vector(reference), drive=lo)
    model = {"entities": entities, "constraints": [
        {"id": 1, "kind": {"type": "fixed", "a": 1}}, {"id": 2, "kind": drive},
    ]}
    targets = [lo + (hi - lo) * (1 - math.cos(math.tau * i / 120)) / 2 for i in range(121)]
    return dict(id="53060_44095911", title="铰链门", unit="°", min=lo, max=hi,
                model=model, driveId=2, expectedDof=0, targets=targets, parts=parts,
                pivot=pivot, axis=axis, _vertices=vertices)


def _transform(pose, points):
    """Apply the reported rotation vector through a unit quaternion."""
    v = pose["rotation"]["vector"]
    angle = math.hypot(*v)
    k = math.sin(angle / 2) / angle if angle else 0
    x, y, z = [k * a for a in v]
    w = math.cos(angle / 2)
    dx, dy, dz = _xyz(pose["translation"])
    for a, b, c in points:
        i, j, h = 2 * (y*c - z*b), 2 * (z*a - x*c), 2 * (x*b - y*a)
        yield (a + w*i + y*h - z*j + dx,
               b + w*j + z*i - x*h + dy,
               c + w*h + x*j - y*i + dz)


def check(scene, reports):
    """Compare every returned vertex with the analytic arc about the source edge."""
    frame, panel = scene["_vertices"]
    if len(reports) != len(scene["targets"]) or len(reports) != 121 or (len(frame), len(panel)) != (40, 8):
        raise ValueError("Missing door frames or OBJ vertices")
    # Infer the hinge line independently from the panel's lower-left OBJ edge.
    px = min(v[0] for v in panel)
    py = min(v[1] for v in panel)
    radius = max(math.hypot(x - px, y - py) for x, y, _ in panel)
    fixed = error = travel = 0.0
    for index, (report, target) in enumerate(zip(reports, scene["targets"])):
        poses = {e["id"]: e["geometry"]["pose"] for e in report["entities"]}
        static = list(_transform(poses[1], frame))
        moving = list(_transform(poses[2], panel))
        if not all(math.isfinite(x) for p in static + moving for x in p):
            raise ValueError(f"Nonfinite OBJ position at frame {index}")
        if index == 0:
            first = moving
        fixed = max(fixed, *(math.dist(a, b) for a, b in zip(static, frame)))
        travel = max(travel, *(math.dist(a, b) for a, b in zip(first, moving)))
        c, s = math.cos(target), math.sin(target)
        for (x, y, z), actual in zip(panel, moving):
            expected = (px + c*(x-px) + s*(y-py), py - s*(x-px) + c*(y-py), z)
            error = max(error, math.dist(actual, expected))
    drift = max(math.dist(a, b) for a, b in zip(first, moving))
    metrics = dict(frames=len(reports), panelVertices=len(panel), frameVertices=len(frame),
                   maxVertexErrorCm=error, maxFixedDriftCm=fixed, maxTravelCm=travel,
                   cycleDriftCm=drift)
    if fixed != 0 or max(error, drift, abs(travel - math.sqrt(2) * radius)) > 1e-6:
        raise ValueError(f"Door motion failed OBJ verification: {metrics}")
    return metrics
