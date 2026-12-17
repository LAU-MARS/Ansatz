"""Independent necessary closure tests for planar 4R and spatial RCCR loops."""

import math

import numpy as np


def sweep_violation(scene, driver_id, start, target):
    return (planar_sweep_violation(scene, driver_id, start, target)
            or cylindrical_sweep_violation(scene, driver_id, start, target))


def cylindrical_loops(scene, driver_id):
    """Enumerate regular R-C-C-R loops in order from the driven revolute."""
    driver = next(j for j in scene["joints"] if j["id"] == driver_id)
    if driver["type"] != "revolute":
        return
    reps = {o["id"]: o["group"] for o in scene["occurrences"].values()}
    edges = {}
    for j in scene["joints"]:
        if j["type"] in ("revolute", "cylindrical"):
            a, b = (reps.get(j[k], j[k]) for k in ("a", "b"))
            if a != b:
                edges.setdefault(a, []).append((b, j))
                edges.setdefault(b, []).append((a, j))
    a, b = (reps.get(driver[k], driver[k]) for k in ("a", "b"))
    if a == b:
        return
    for support, arm, sign in ((a, b, 1), (b, a, -1)):
        axis = sign * np.array(driver["axis"], dtype=float)
        axis /= np.linalg.norm(axis)

        def project(v):
            return v - axis * (axis @ v)

        for link, first in edges[arm]:
            if first["type"] != "cylindrical" or link == support:
                continue
            for other, second in edges[link]:
                if second["type"] != "cylindrical" or other in (arm, support):
                    continue
                for end, follower in edges[other]:
                    if (follower["type"] != "revolute" or end != support
                            or np.linalg.norm(project(follower["axis"])) > 1e-12):
                        continue
                    driving_crank = np.linalg.norm(project(first["axis"])) <= 1e-12
                    o, p, s, h = ((driver, first, second, follower) if driving_crank
                                  else (follower, second, first, driver))
                    line = project(s["axis"])
                    if np.linalg.norm(project(p["axis"])) > 1e-12 or np.linalg.norm(line) <= 1e-12:
                        continue
                    ho = project(np.subtract(o["origin"], h["origin"]))
                    op = project(np.subtract(p["origin"], o["origin"]))
                    if min(np.linalg.norm(op), np.linalg.norm(ho)) <= 1e-12:
                        continue
                    ids = (driver_id, first["id"], second["id"], follower["id"])
                    yield ids, axis, o, p, s, h


def cylindrical_branch(loop, start, current, reps):
    """Signed distance along the cylinder line, scaled by the lever length."""
    ids, _, o, p, s, h = loop

    def body(joint):
        return reps.get(joint["a"], joint["a"])

    def point(joint):
        i = body(joint)
        t, r = current[i]
        return t + r @ (joint["origin"] - start[i][0])

    axis = current[body(p)][1] @ p["axis"]
    line = current[body(s)][1] @ s["axis"]
    direction = line - axis * (axis @ line)
    lever = point(p) - point(h if ids[0] == o["id"] else o)
    lever -= axis * (axis @ lever)
    norm = np.linalg.norm(direction) * np.linalg.norm(lever)
    if norm <= 1e-12:
        raise ValueError("singular RCCR branch")
    value = float(direction @ lever) / norm
    return (1 if value > 0 else -1 if value < 0 else 0), abs(value)


def cylindrical_sweep_violation(scene, driver_id, start, target):
    """Prove a gap between a crank circle and a translating cylinder line.

    O and H are parallel revolutes on a common support. The crank from O
    carries a parallel cylinder P. The arm from H carries an inclined
    cylinder S. On the plane normal to the revolutes, P follows a circle
    about O and must lie on the line through its initial point parallel to
    S, rotated about H. Sliding along P disappears under projection.
    """
    for ids, axis, o, p, s, h in cylindrical_loops(scene, driver_id):
        def project(v):
            return v - axis * (axis @ v)

        line = project(s["axis"])
        normal = np.cross(axis, line / np.linalg.norm(line))
        ho = project(np.subtract(o["origin"], h["origin"]))
        op = project(np.subtract(p["origin"], o["origin"]))
        radius = float(np.linalg.norm(op))
        offset = float(normal @ (ho + op))
        # With H driven, the rotating line must intersect O's circle. With
        # O driven, P must stay outside H's disk of radius |offset|. Find
        # extrema analytically through wraps.
        driving_crank = driver_id == o["id"]
        moving = op if driving_crank else normal
        for angle in _extrema(ho, moving, axis, start, target):
            rotated = moving * math.cos(angle) + np.cross(axis, moving) * math.sin(angle)
            if driving_crank:
                required, available = abs(offset), float(np.linalg.norm(ho + rotated))
            else:
                required, available = abs(float(rotated @ ho) - offset), radius
            gap = required - available
            if gap > 1e-7 * max(1., radius, np.linalg.norm(ho)):
                return dict(kind="rccr", driver=driver_id, target=angle, gap=gap,
                            jointIds=list(ids), required=required, maximum=available,
                            offset=offset, radius=radius)
    return None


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
