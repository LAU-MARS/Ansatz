"""Replay both bearing-holder CLI reports using only Python and NumPy.

The expected obstruction sets are frozen from the two STEP subassemblies.
They check the importer and planning order, not general collision freedom.
Check every stored pose against measured travel, independent of the solver's
reported joint coordinates, then rewind the sparse frames to the installed pose.
"""

import argparse
import json
from pathlib import Path

import numpy as np

INPUTS = Path(__file__).resolve().parents[2] / "local-data/grabcad/lab/inputs"
TOL = 1e-6
LEAD = 0.7  # assumed M4 coarse thread, mm per revolution

# Housing, allowed Z signs and obstacles in the installed assembly. The right
# bearing would pass through the screw heads as well as the cover.
CASES = {
    "right": (38, {
        39: (1, [40, 41, 42, 43, 44]), 40: (1, [41, 42, 43, 44]),
        41: (1, []), 42: (1, []), 43: (1, []), 44: (1, []),
    }),
    "left": (29, {
        30: (-1, [34]), 31: (1, [32, 33]), 32: (1, []), 33: (1, []),
        34: (-1, [35, 36, 37]), 35: (-1, []), 36: (-1, []), 37: (-1, []),
    }),
}
SCREWS = {32, 33, 35, 36, 37, 41, 42, 43, 44}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def near(actual, expected, message):
    a, b = np.asarray(actual), np.asarray(expected)
    check(a.shape == b.shape and np.all(np.abs(a - b) <= TOL), message)


def indexed(rows, ids):
    result = {row["id"]: row for row in rows}
    check(len(result) == len(rows) and result.keys() == ids, f"unexpected IDs {list(result)}")
    return result


def xyz(point):
    return [point[k] for k in "xyz"]


def check_plan(plan, report, base, paths):
    parts = indexed(plan["parts"], {base, *paths})
    check(report["complete"] and not report["blocked"], "blocked plan")
    check({i for i, p in parts.items() if p.get("fixed")} == {base}, "unexpected fixed parts")
    near(plan["clearance"], 35.0, "unexpected clearance")
    removed = set()
    for step in report["steps"]:
        i = step["id"]
        sign, blockers = paths[i]
        axis = [0, 0, sign]
        part = parts[i]
        direction, = part["directions"]
        check(direction["axis"] == step["axis"] == axis and step["source"] == "host",
              f"{i}: wrong path")
        check(sorted(direction["blockers"]) == blockers, f"{i}: changed blocker set")
        after = [30] if i in (32, 33) else []
        check(part.get("after", []) == after, f"{i}: changed operator preference")
        check(i not in removed and set(blockers + after) <= removed,
              f"{i}: invalid extraction order")
        front, back = ("max", "min") if sign > 0 else ("min", "max")
        boundary = max(sign * p[front][2] for p in parts.values())
        reach = sign * part[back][2] + step["distance"] - boundary
        check(reach >= plan["clearance"] - TOL, f"{i}: insufficient clearance")
        near(step["offset"], np.array(axis) * step["distance"], f"{i}: wrong offset")
        removed.add(i)
    check(removed == paths.keys(), "missing removals")
    return parts


def pose(row):
    # These fixtures allow only Z rotations. Compare orientations modulo 2π
    # while retaining the signed phase for unwrapping each drive below.
    x, y, z = row["rotation"]
    near([x, y], [0, 0], f"{row['id']}: off-axis rotation")
    return np.array([*row["translation"], np.cos(z), np.sin(z)])


def check_frames(segment, i, state, sign, distance, screw):
    frames = segment["frames"]
    times = [f["t"] for f in frames]
    check(len(times) >= 2 and times[0] == 0 and times[-1] == 1 and np.all(np.diff(times) > 0),
          f"{i}: invalid frame times")
    # The fixtures only have independent, housing-mounted joints. No passive
    # body should move while a single component is being extracted.
    values = np.array([pose(indexed(f["poses"], {i})[i]) for f in frames])
    near(values[0], state[i], f"{i}: discontinuous segment boundary")
    displacement = values[:, :3] - state[i][:3]
    near(displacement[:, :2], np.zeros((len(frames), 2)), f"{i}: transverse motion")
    travel = displacement[:, 2] * sign
    check(np.all(np.diff(travel) >= -TOL), f"{i}: reversed travel")
    near(travel[-1], distance, f"{i}: wrong segment endpoint")
    phase = np.unwrap(np.arctan2(values[:, 4], values[:, 3]))
    angle = sign * (phase - phase[0])
    if screw:
        # A skipped revolution is invisible to an endpoint rotation comparison.
        check(np.all(np.diff(travel) < LEAD / 2), f"{i}: ambiguous thread winding")
        near(angle * (LEAD / (2 * np.pi)), travel, f"{i}: thread lead mismatch")
    else:
        near(angle, np.zeros_like(travel), f"{i}: rotation during straight travel")
    state[i] = values[-1]


def verify(folder, case):
    def read(suffix):
        return json.loads((folder / f"{case}.{suffix}.json").read_text("utf-8"))

    base, paths = CASES[case]
    plan = read("plan.report")
    parts = check_plan(read("plan"), plan, base, paths)
    sequence, report = read("sequence"), read("sequence.report")
    check(report["complete"] and not report["blocked"], "blocked sequence")
    model = sequence["model"]
    entities = indexed(model["entities"], parts.keys())
    joints = indexed(model["constraints"], parts.keys())
    check(joints[base]["kind"] == {"type": "fixed", "a": base}, "missing fixed housing")
    limits = {row["joint_id"]: row for row in sequence["limits"]}
    check(len(limits) == len(sequence["limits"]) and limits.keys() == paths.keys(), "bad limits")
    installed = {}
    for i, part in parts.items():
        pivot = np.zeros(3) if i == base else (np.array(part["min"]) + part["max"]) / 2
        check(entities[i]["geometry"]["type"] == "rigid3", f"{i}: expected rigid body")
        p = entities[i]["geometry"]["pose"]
        near(xyz(p["translation"]), pivot, f"{i}: wrong pivot")
        near(p["rotation"]["vector"], [0, 0, 0], f"{i}: initial rotation")
        installed[i] = np.array([*pivot, 1., 0.])
    state = installed.copy()
    actions = sequence["steps"]
    segments = report["segments"]
    check(len(segments) == len(actions), "missing segments")
    k = 0
    for step in plan["steps"]:
        i, axis = step["id"], step["axis"]
        joint, sign = joints[i]["kind"], axis[2]
        screw = i in SCREWS
        check(joint["type"] == ("helical" if screw else "prismatic")
              and (joint["a"], joint["b"]) == (base, i), f"{i}: unexpected joint")
        for side, origin in [("a_axis", installed[i][:3]), ("b_axis", [0, 0, 0])]:
            near(xyz(joint[side]["origin"]), origin, f"{i}: bad joint origin")
            near(xyz(joint[side]["direction"]), axis, f"{i}: bad joint axis")
        distance = step["distance"]
        if screw:
            near(joint["lead"], LEAD, f"{i}: wrong thread lead")
            front, back = ("max", "min") if sign > 0 else ("min", "max")
            distance = sign * (parts[base][front][2] - parts[i][back][2])
            check(0 < distance < step["distance"], f"{i}: invalid thread engagement")
        channel = "slide" if screw else None
        limit = limits[i]
        check(limit.get("coordinate") == channel, f"{i}: wrong limit coordinate")
        near([limit["min"], limit["max"]], [0, distance], f"{i}: wrong limit range")
        recipe = ["drive", "release", "translate"] if screw else ["drive", "release"]
        for action in recipe:
            check(k < len(actions), f"{i}: missing {action}")
            cmd, seg = actions[k], segments[k]
            check(cmd["action"] == action and seg["step"] == k
                  and seg["duration_ms"] == cmd.get("duration_ms", 0), f"{i}: wrong action {k}")
            k += 1
            if action != "drive":
                check(seg["max_residual"] is None, f"{i}: residual on non-solver action")
            if action == "release":
                check(cmd["constraints"] == [i] and not seg["frames"], f"{i}: incorrect release")
                continue
            check(seg["duration_ms"] > 0, f"{i}: empty motion")
            if action == "drive":
                check(cmd["joint_id"] == i and 0 <= seg["max_residual"] <= TOL, f"{i}: bad drive")
                check(cmd.get("coordinate") == channel, f"{i}: wrong drive coordinate")
                near(cmd["target"], distance, f"{i}: wrong disengagement target")
            else:
                distance = step["distance"] - distance
                check(cmd["id"] == i, f"{i}: wrong free body")
                near(cmd["offset"], np.array(axis) * distance, f"{i}: wrong free travel")
            check_frames(seg, i, state, sign, distance, screw and action == "drive")
        near(state[i][:3] - installed[i][:3], step["offset"], f"{i}: plan endpoint mismatch")
    check(k == len(actions), "extra actions")
    final = indexed(report["final_poses"], parts.keys())
    for i, row in final.items():
        near(pose(row), state[i], f"{i}: final pose mismatch")
    for seg in reversed(segments):
        for n, frame in enumerate(reversed(seg["frames"])):
            for row in frame["poses"]:
                i = row["id"]
                if n == 0:
                    near(pose(row), state[i], f"{i}: jump during reassembly")
                state[i] = pose(row)
    for i in parts:
        near(state[i], installed[i], f"{i}: reassembly drift")
    frames = sum(len(s["frames"]) for s in segments)
    print(f"{case}: {len(paths)} removals, {k} actions, {frames} frames, round trip OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="?", type=Path, default=INPUTS)
    args = parser.parse_args()
    for name in CASES:
        verify(args.inputs, name)
