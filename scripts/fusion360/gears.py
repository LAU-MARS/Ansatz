"""Map the Gallery roller's three shaft groups into an Ansatz kinematic model."""

import json
import math
from pathlib import Path
import subprocess

import numpy as np


SAMPLE = "54660_4b18a395"
SHAFTS = ("Rev6", "Rev3", "Rev4")  # handle, intermediate, output
COLORS = ("#e08533", "#14857d", "#3371a7")


def xyz(value):
    return np.array([value[c] for c in "xyz"], dtype=float)


def vec(value):
    return dict(zip("xyz", map(float, value)))


def world_points(points, transform):
    basis = np.array([xyz(transform[c + "_axis"]) for c in "xyz"])
    if not np.allclose(basis @ basis.T, np.eye(3), atol=1e-9):
        raise ValueError("Expected rigid occurrence coordinates")
    return points @ basis + xyz(transform["origin"])


def teeth_at_tips(points, pivot):
    # Each tip has two corner angles in the OBJ, repeated at both end faces.
    radial = points[:, :2] - pivot[:2]
    radii = np.linalg.norm(radial, axis=1)
    x, y = radial[radii > radii.max() - 1e-5].T
    angles = np.unique(np.arctan2(y, x).round(7))
    gaps = np.diff(np.r_[angles, angles[0] + math.tau])
    n = int(np.count_nonzero(gaps > gaps.mean()))
    if n != 23 or len(gaps) != 2*n or not np.allclose(gaps[::2] + gaps[1::2], math.tau/n):
        raise ValueError("Unexpected tooth profile in sample OBJ")
    return n


def make(folder: Path):
    data = json.loads((folder / "assembly.json").read_bytes())
    occurrences = data["occurrences"]
    if len(occurrences) != 44 or any(data["tree"]["root"].values()):
        raise ValueError("Expected the flat 44-occurrence roller assembly")
    joints = {j["name"]: j for group in ("joints", "as_built_joints")
              for j in (data.get(group) or {}).values()}
    # Use world-aligned frames centered on each shaft at the authored pose.
    # The frame's rotation vector then represents motion relative to that pose.
    zero = vec([0, 0, 0])
    pivots = {1: [0., 0., 0.]}
    groups = {}
    constraints = [{"id": 1, "kind": {"type": "fixed", "a": 1}}]
    teeth = []
    samples = {}
    for i, name in enumerate(SHAFTS):
        joint = joints[name]
        cid, entity = int(name[3:]), i + 2
        body = joint["occurrence_one"]
        base = occurrences[joint["occurrence_two"]]
        motion = joint["joint_motion"]
        if not (base["is_grounded"] and motion["joint_type"] == "RevoluteJointType"
                and motion["rotation_axis"] == "ZAxisJointDirection"):
            raise ValueError(f"Invalid shaft {name}")
        a, b = (joint["geometry_or_origin_" + side] for side in ("two", "one"))
        pivot, axis = xyz(a["origin"]), xyz(b["primary_axis_vector"])
        aligned = xyz(a["primary_axis_vector"]) * (-1 if joint["is_flipped"] else 1)
        if not (np.allclose(pivot, xyz(b["origin"]), atol=1e-9, rtol=0)
                and np.allclose(aligned, axis) and np.allclose(axis, [0, 0, 1])):
            raise ValueError(f"Misaligned joint frames for {name}")
        pivots[entity] = pivot.tolist()
        kind = {"type": "revolute", "a": 1, "b": entity,
                "a_axis": {"origin": vec(pivot), "direction": vec(aligned)},
                "b_axis": {"origin": zero, "direction": vec(axis)},
                "a_ref": vec(xyz(a["secondary_axis_vector"])),
                "b_ref": vec(xyz(b["secondary_axis_vector"]))}
        if i == 0:
            kind["drive"] = 0.
        constraints.append({"id": cid, "kind": kind})
        groups[body] = entity
        occ = occurrences[body]
        path = folder / data["bodies"][next(iter(occ["bodies"]))]["obj"]
        vertices = np.array([[float(v) for v in line.split()[1:4]]
                             for line in path.read_text().splitlines() if line.startswith("v ")])
        points = world_points(vertices, occ["transform"])
        teeth.append(teeth_at_tips(points, pivot))
        samples[entity] = points - pivot

    # External meshes inferred for this experiment. Fusion has no gear couplings here.
    for i, (a, b) in enumerate(((6, 3), (3, 4))):
        constraints.append({"id": 101+i, "kind": {
            "type": "transmission", "joint_a": a, "joint_b": b,
            "ratio": -teeth[i] / teeth[i+1]}})

    # Attach the rigid crank parts, including the handle, to the input shaft.
    rigid = [(j["occurrence_one"], j["occurrence_two"]) for j in joints.values()
             if j["joint_motion"]["joint_type"] == "RigidJointType"]
    for _ in range(len(occurrences)):
        before = len(groups)
        for a, b in rigid:
            if a in groups:
                groups[b] = groups[a]
            elif b in groups:
                groups[a] = groups[b]
        if len(groups) == before:
            break
    if sorted(groups.values()) != [2]*8 + [3, 4]:
        raise ValueError("Unexpected rigid shaft grouping")
    parts = []
    for key, occ in occurrences.items():
        entity = groups.get(key, 1)
        body_id, = occ["bodies"]
        color = COLORS[entity-2] if entity > 1 else "#a7b6c5"
        if occ["name"].startswith(("stopka", "rurka", "uchwyt:")):
            color = "#4f6378"
        parts.append({"entity": entity, "obj": data["bodies"][body_id]["obj"],
                      "name": occ["name"], "occurrence": key, "color": color,
                      "transform": occ["transform"], "center": pivots[entity]})
    entities = [{"id": i, "geometry": {"type": "rigid3", "pose": {
        "translation": vec(p), "rotation": {"vector": [0., 0., 0.]}}}}
        for i, p in pivots.items()]
    return {"id": SAMPLE, "title": "手摇辊轮", "model": {
        "entities": entities, "constraints": constraints}, "driveId": 6,
        "min": 0., "max": math.tau, "unit": "°", "expectedDof": 0,
        "targets": [math.radians(2*i) for i in range(181)],
        "parts": parts, "teeth": teeth, "pivot": pivots[2], "axis": [0, 0, 1],
        "_samples": samples}


def check(scene, reports):
    """Check actual OBJ vertices against independent planar rotations at every step."""
    maximum = drift = step = 0.
    prior = {}
    traces = {k: [] for k in (2, 3, 4)}
    if len(reports) != 181 or not np.allclose(scene["targets"], np.linspace(0, math.tau, 181),
                                             atol=1e-12, rtol=0):
        raise ValueError("Expected a complete 360 degree sweep in two degree steps")
    initial = scene["model"]["entities"]
    for target, report in zip(scene["targets"], reports, strict=True):
        poses = {e["id"]: e["geometry"]["pose"] for e in report["entities"]}
        if poses[1] != initial[0]["geometry"]["pose"]:
            raise ValueError("Moving ground")
        for body, sign in ((2, 1), (3, -1), (4, 1)):
            pose = poses[body]
            pivot = xyz(initial[body-1]["geometry"]["pose"]["translation"])
            t = xyz(pose["translation"])
            drift = max(drift, float(np.linalg.norm(t - pivot)))
            # Rodrigues applied directly to all shaft and roller vertices.
            v = scene["_samples"][body]
            w = np.array(pose["rotation"]["vector"])
            theta = np.linalg.norm(w)
            u = w / theta if theta else w
            actual = v + np.cross(u, v)*np.sin(theta) + np.cross(u, np.cross(u, v))*(1-np.cos(theta)) + t
            if not np.isfinite(actual).all():
                raise ValueError("Non-finite mesh coordinates")
            x, y = (actual - pivot)[np.argmax(np.linalg.norm(v[:, :2], axis=1)), :2]
            traces[body].append(math.atan2(y, x))
            c, s = math.cos(target), sign * math.sin(target)
            expected = v @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + pivot
            maximum = max(maximum, float(np.max(np.linalg.norm(actual - expected, axis=1))))
            if body in prior:
                step = max(step, float(np.max(np.linalg.norm(actual - prior[body], axis=1))))
            prior[body] = actual
    degrees = [math.degrees(np.unwrap(t)[-1] - t[0]) for t in traces.values()]
    if (not np.allclose(degrees, [360, -360, 360], atol=1e-5, rtol=0)
            or maximum > 1e-7 or drift > 1e-8 or step < .01):
        raise ValueError(f"Invalid gear motion: {maximum=}, {drift=}, {step=}")
    return {"maxVertexErrorCm": maximum, "maxPivotDriftCm": drift,
            "maxVertexStepCm": step, "teeth": scene["teeth"], "shaftDegrees": degrees}


def check_coupling(out, solver):
    """Remove couplings in reverse order and check which shafts follow one 2° step."""
    source = (out / "corpus/0023/model.json").read_bytes()  # 44° -> 46°
    results = []
    for links, expected in ((2, [46, -46, 46]), (1, [46, -46, 44]), (0, [46, -44, 44])):
        model = json.loads(source)
        model["constraints"] = [c for c in model["constraints"]
                                if c["kind"]["type"] != "transmission" or c["id"] <= 100+links]
        report = json.loads(subprocess.check_output(
            [solver, "solve"], input=json.dumps(model).encode(), timeout=10))
        diag = report["diagnostics"]
        measured = {j["constraint_id"]: math.degrees(j["value"]) for j in diag["joints"]}
        angles = [measured[k] for k in (6, 3, 4)]
        if (report["outcome"] != "converged" or diag["dof_remaining"] != 2-links
                or not np.allclose(angles, expected, atol=1e-5, rtol=0)):
            raise ValueError(f"Inconsistent follower motion with {links} links: {angles}")
        results.append({"links": links, "dof": diag["dof_remaining"], "degrees": angles})
    return results
