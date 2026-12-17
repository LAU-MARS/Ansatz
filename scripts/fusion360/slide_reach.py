"""Independent reach tests for the internal revolute or slide of R-R-P-R.

O and H are bearings on a common (possibly moving) link. D joins the
crank OD to one half of the slider. In crank coordinates, H-D equals
R_n(s t) (H0-D + lambda u), where u is the guide axis. Projection onto
R_n(s t) w with w = unit(n x u) eliminates lambda for *any* travel.

In the same frame the vector OH rotates about O's axis v. Its projection
is bounded by the transverse radius plus |v·OH| |n x v|, since the test
direction is perpendicular to n. The second term protects tilted pivots
even when a large axial separation magnifies a small angular difference.

For a slide input the distance from H to D projected perpendicular to n
is known. The two other projected side lengths must form a triangle with
it. Evaluate the entire interval including the minimum of the quadratic.
"""
import math

import numpy as np


def _loops(scene, driver):
    groups = {o["id"]: o["group"] for o in scene["occurrences"].values()}
    pins = {groups.get(i, i) for key in ("grounded", "references", "context")
            for i in scene.get(key, [])}

    def body(i):
        return 0 if groups.get(i, i) in pins else groups.get(i, i)

    links = {}
    active = None
    for j in sorted(scene["joints"], key=lambda j: j["id"]):
        if j["type"] not in ("revolute", "prismatic"):
            continue
        a, b = body(j["a"]), body(j["b"])
        if a == b:
            continue
        if j["id"] == driver:
            active = (j, a, b)
            continue
        links.setdefault(a, []).append((b, j))
        links.setdefault(b, []).append((a, j))
    if not active:
        return
    j, a, b = active
    sliding = j["type"] == "prismatic"
    for left, right, sign in ((a, b, 1), (b, a, -1)):
        for x, first in links.get(left, []):
            if first["type"] != "revolute" or x == right:
                continue
            for y, last in links.get(right, []):
                if last["type"] != ("revolute" if sliding else "prismatic") or y in (left, x):
                    continue
                for end, opposite in links.get(y, []):
                    if end == x and opposite["type"] == "revolute":
                        if sliding:
                            yield opposite, first, j, last, sign
                        else:
                            yield first, j, last, opposite, sign


def _candidates(start, goal, a, b):
    yield start
    yield goal
    phase = math.atan2(b, a)
    direction = 1 if goal > start else -1
    for extremum in (phase, phase + math.pi):
        travel = (direction * (extremum - start)) % math.tau
        if 0. < travel < abs(goal - start):
            yield start + direction * travel


def proof(scene, driver, start, goal):
    """Return a separating direction at an endpoint or interior extremum."""
    if (scene.get("sourceIssues") or not math.isfinite(start) or not math.isfinite(goal)
            or max(abs(start), abs(goal)) > 1e6):
        return None
    for o, d, p, h, sign in _loops(scene, driver):
        joints = (o, d, p, h)
        if any(j.get("offset", 0.) != 0. or j.get("roll", 0.) != 0.
               or j.get("a_ref") != j.get("b_ref") for j in joints):
            continue
        axes = [np.asarray(j["axis"], dtype=float) for j in joints]
        if not all(math.isclose(math.hypot(*v), 1., rel_tol=1e-12) for v in axes):
            continue
        v, n, u, z = (axis / math.hypot(*axis) for axis in axes)
        tilt = math.hypot(*np.cross(n, v))
        if max(tilt, math.hypot(*np.cross(n, z)), abs(n @ u)) > 1e-10:
            continue
        w = np.cross(n, u)
        w /= math.hypot(*w)
        crank = np.subtract(d["origin"], o["origin"])
        support = np.subtract(h["origin"], o["origin"])
        a = float(w @ crank)
        b = float(sign * np.cross(n, w) @ crank)
        offset = float(w @ (support - crank))
        maximum = math.hypot(*np.cross(v, support)) + tilt * abs(float(v @ support))
        scale = max(1., math.hypot(*crank), math.hypot(*support))
        if not math.isfinite(scale) or min(maximum, math.hypot(a, b)) <= 1e-12 * scale:
            continue
        if driver == p["id"]:
            minimum = max(0., abs(float(n @ v)) * math.hypot(*np.cross(v, support))
                          - tilt * abs(float(v @ support)))
            radius = math.hypot(*np.cross(n, crank))
            low, high = max(0., minimum - radius, radius - maximum), radius + maximum
            base, delta = np.cross(n, support - crank), sign * np.cross(n, u)
            closest = -float(base @ delta) / float(delta @ delta)
            for t in (start, goal, closest):
                if not min(start, goal) <= t <= max(start, goal):
                    continue
                required = math.hypot(*(base + t * delta))
                gap = max(low - required, required - high)
                if gap > 1e-7 * max(scale, abs(t)):
                    return dict(kind="rrpr", driver=driver, start=start, target=goal, at=t,
                                jointIds=[j["id"] for j in joints], gap=gap, required=required,
                                minimum=low, maximum=high)
            continue
        for t in _candidates(start, goal, a, b):
            required = abs(a * math.cos(t) + b * math.sin(t) + offset)
            gap = required - maximum
            if gap > 1e-7 * scale:
                return dict(kind="rrpr", driver=driver, start=start, target=goal, at=t,
                            jointIds=[j["id"] for j in joints], gap=gap, required=required,
                            maximum=maximum, offset=offset)
    return None
