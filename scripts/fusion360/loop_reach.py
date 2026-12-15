"""Independent, necessary closure test for a driven planar 4R subloop."""

import math

import numpy as np


def planar_reach_violation(scene, driver_id, target):
    """Find an impossible diagonal in cm at a snapshot-relative target (rad)."""
    return planar_sweep_violation(scene, driver_id, target, target)


def planar_sweep_violation(scene, driver_id, start, target):
    """Find an impossible diagonal anywhere on the unwrapped input interval.

    The witness target is the angle (rad) where the contradiction was found.
    A missing witness does not certify reachability, continuity or joint limits.
    The test uses Fusion world pivots and welded groups only, without a pose
    from the solver. B is the driven joint. Work in the frame of its a body
    (link AB), so link BC on its b body rotates by the signed target.
    """
    driver = next(j for j in scene["joints"] if j["id"] == driver_id)
    if driver["type"] != "revolute":
        return None
    reps = {o["id"]: o["group"] for o in scene["occurrences"].values()}
    left, right = (reps.get(driver[k], driver[k]) for k in ("a", "b"))
    if left == right:
        return None
    normal = np.array(driver["axis"], dtype=float)
    normal /= np.linalg.norm(normal)
    edges = {}
    for j in scene["joints"]:
        if j["type"] != "revolute" or np.linalg.norm(np.cross(normal, j["axis"])) > 1e-12:
            continue
        a, b = (reps.get(j[k], j[k]) for k in ("a", "b"))
        if a != b:
            edges.setdefault(a, []).append((b, j))
            edges.setdefault(b, []).append((a, j))

    def planar(j):
        v = np.subtract(j["origin"], driver["origin"])
        return v - normal * (normal @ v)

    # Enumerate three-edge alternatives to B, including loops embedded in
    # larger mechanisms. The four bodies must be distinct after welding.
    for u, a in edges.get(left, []):
        if u == right:
            continue
        for v, d in edges[u]:
            if v in (left, right):
                continue
            for w, c in edges[v]:
                if w != right:
                    continue
                ba, bc, bd = map(planar, (a, c, d))
                ab, bc_length = float(np.linalg.norm(ba)), float(np.linalg.norm(bc))
                ad, cd = float(np.linalg.norm(bd - ba)), float(np.linalg.norm(bd - bc))
                # Axially stacked copies of one link can form a graph cycle
                # with coincident pivots, which has no four-bar toggle.
                if min(ab, bc_length, ad, cd) <= 1e-12:
                    continue
                minimum, maximum = abs(ad - cd), ad + cd
                for angle in _extrema(ba, bc, normal, start, target):
                    rotated = bc * math.cos(angle) + np.cross(normal, bc) * math.sin(angle)
                    required = float(np.linalg.norm(rotated - ba))
                    gap = max(minimum - required, required - maximum)
                    # Avoid claiming a contradiction at a tangent. Scale the
                    # clearance by the lever arms for angular roundoff as well.
                    if gap > 1e-7 * max(1., maximum, ab, bc_length):
                        return dict(jointIds=[a["id"], driver_id, c["id"], d["id"]],
                                    driver=driver_id, target=angle, required=required,
                                    minimum=minimum, maximum=maximum, gap=gap)
    return None


def _extrema(ba, bc, normal, start, target):
    """AC can only turn around when BA and the rotated BC are collinear."""
    yield start
    if target == start:
        return
    yield target
    aligned = math.atan2(normal @ np.cross(bc, ba), bc @ ba)
    direction = 1 if target > start else -1
    for phase in (aligned, aligned + math.pi):
        # Each extremum repeats every turn. One occurrence suffices even on
        # a multi-turn drive, and no stepping grid can miss a narrow gap.
        travel = (direction * (phase - start)) % math.tau
        if 0 < travel < abs(target - start):
            yield start + direction * travel
