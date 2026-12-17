"""Independent snapshot kinematics checks, not the solver's reported residuals."""

import math

import numpy as np


def vector(point):
    return np.array([point[k] for k in "xyz"], dtype=float)


def rotation(w):
    """Rodrigues rotation, radians. Small vectors retain their direction."""
    angle = math.hypot(*w)
    if not angle:
        return np.eye(3)
    x, y, z = np.asarray(w) / angle
    cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle) * cross + 2 * math.sin(angle / 2) ** 2 * (cross @ cross)


def poses(entities):
    data = {}
    for entity in entities:
        pose = entity["geometry"]["pose"]
        data[entity["id"]] = vector(pose["translation"]), rotation(pose["rotation"]["vector"])
    if len(data) != len(entities) or not all(np.all(np.isfinite(m)) for p in data.values() for m in p):
        raise ValueError("duplicate entity or nonfinite pose")
    return data


def angle(matrix):
    x, y, z = matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0], matrix[1, 0] - matrix[0, 1]
    return math.atan2(math.hypot(x, y, z), matrix.trace() - 1)


def distance(before, after):
    """Max body-origin shift in cm and angular displacement in radians."""
    return (max(np.linalg.norm(after[i][0] - t) for i, (t, _) in before.items()),
            max(angle(after[i][1] @ r.T) for i, (_, r) in before.items()))


def direction(axis, coordinate):
    """Drive projection in body A, which is world-aligned at import."""
    if coordinate in ("rx", "ry", "rz"):
        return np.eye(3)["xyz".index(coordinate[-1])]
    if coordinate in ("u", "v"):
        u = np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))])
        u /= np.linalg.norm(u)
        return u if coordinate == "u" else np.cross(axis, u)
    if coordinate in ("rotation", "slide"):
        return axis
    raise ValueError("unknown coordinate")


def angular_coordinate(coordinate):
    return coordinate in ("rotation", "rx", "ry", "rz")


class Checker:
    """Use world pivots/axes + weld map, independently of Rust model anchors."""

    def __init__(self, scene):
        self.start = poses(scene["model"]["entities"])
        self.rep = {o["id"]: o["group"] for o in scene["occurrences"].values()}
        pinned = scene["grounded"] + scene["references"] + scene["context"]
        self.fixed = {self.rep[i] for i in pinned}
        self.joints = []
        for j in scene["joints"]:
            # Virtual PinSlot carriages are independent entity IDs.
            a, b = (self.rep.get(j[k], j[k]) for k in ("a", "b"))
            if a != b:
                self.joints.append((j, a, b, np.array(j["axis"]), np.array(j["origin"])))

    def measure(self, current, drive, coordinate):
        """Measure scalar motion directly from the world poses and source pivot."""
        _, a, b, axis, p = next(s for s in self.joints if s[0]["id"] == drive)
        ta, ra = current[a]
        tb, rb = current[b]
        n = direction(axis, coordinate)
        if not angular_coordinate(coordinate):
            delta = tb + rb @ (p - self.start[b][0]) - ta - ra @ (p - self.start[a][0])
            return float(delta @ (ra @ n))
        # Project relative rotation onto two transverse directions. The
        # closest SO(2) rotation gives twist without using a quaternion.
        r = ra.T @ rb
        u = direction(n, "u")
        v = np.cross(n, u)
        x, y = u @ r @ u + v @ r @ v, v @ r @ u - u @ r @ v
        if math.hypot(x, y) < 1e-20:
            raise ValueError("undefined transverse rotation")
        return math.atan2(y, x)

    def mobility(self, drive=None, coordinate=None):
        """Local DOF at snapshot from instantaneous velocity compatibility.

        At a shared point p, relative linear velocities must agree except
        along translation freedoms. Angular velocity is independent. Use a
        world-space twist representation for the rank check.
        """
        free = sorted(set(self.start) - self.fixed)
        if not free:
            return 0
        columns = {i: slice(6 * n, 6 * n + 6) for n, i in enumerate(free)}
        rows = []
        eye = np.eye(3)
        for j, a, b, axis, p in self.joints:
            typ = j["type"]
            parallel = np.outer(axis, axis)
            transverse = eye - parallel
            linear, angular = {
                "revolute": (eye, transverse), "prismatic": (transverse, eye),
                "cylindrical": (transverse, transverse), "spherical": (eye, 0 * eye),
                "mate": (parallel, transverse),
            }[typ]
            if j["id"] == drive:
                if coordinate is None:
                    linear = angular = eye
                else:
                    n = direction(axis, coordinate)
                    if angular_coordinate(coordinate):
                        angular = angular + np.outer(n, n)
                    else:
                        linear = linear + np.outer(n, n)
            block = np.zeros((6, len(free) * 6))
            for sign, body in [(-1, a), (1, b)]:
                if body in columns:
                    lever = p - self.start[body][0]
                    turns = np.cross(eye, lever).T
                    block[:, columns[body]] = sign * np.block([[linear, linear @ turns],
                                                              [0 * eye, angular]])
            rows.append(block)
        if not rows:
            return 6 * len(free)
        matrix = np.vstack(rows)
        triples = matrix.reshape(len(matrix), -1, 3)
        norm = np.linalg.norm(triples, axis=(0, 2))
        triples /= np.where(norm > 0, norm, 1)[None, :, None]
        singular = np.linalg.svd(matrix, compute_uv=False)
        return int(6 * len(free) - np.count_nonzero(singular > singular[0] * 1e-10))

    def verify(self, current, drive=None, target=None, coordinate=None, *, phases=None):
        """Max errors and limit violations. Pass a fresh phases dict per continuous trace."""
        if set(self.start) != set(current):
            raise ValueError("missing or unexpected body")
        linear = angular = 0.
        hits = []
        if coordinate is not None:
            residual = self.measure(current, drive, coordinate) - target
            if angular_coordinate(coordinate):
                angular = abs(math.remainder(residual, math.tau))
            else:
                linear = abs(residual)
        for i in self.fixed:
            t, r = current[i]
            linear = max(linear, np.linalg.norm(t - self.start[i][0]))
            angular = max(angular, angle(r))
        for j, a, b, axis, p in self.joints:
            ta, ra = current[a]
            tb, rb = current[b]
            pos_a = ta + ra @ (p - self.start[a][0])
            pos_b = tb + rb @ (p - self.start[b][0])
            delta = pos_b - pos_a
            typ = j["type"]
            u, v = ra @ axis, rb @ axis
            slide = float(delta @ u)
            if typ == "mate":
                error = abs(slide)
            elif typ in ("cylindrical", "prismatic"):
                error = np.linalg.norm(delta - slide * u)
            else:
                error = np.linalg.norm(delta)
            linear = max(linear, error)
            if typ == "prismatic":
                angular = max(angular, angle(rb @ ra.T))
            elif typ != "spherical":
                angular = max(angular, math.atan2(np.linalg.norm(np.cross(u, v)), u @ v))
            for channel, limits in j.get("coordinateLimits", {}).items():
                q = slide
                if channel == "rotation":
                    q = self.measure(current, j["id"], channel)
                    if phases is not None:
                        prior = phases.get(j["id"], 0.)
                        q = prior + math.remainder(q - prior, math.tau)
                        phases[j["id"]] = q
                        if drive == j["id"] and coordinate == channel:
                            angular = max(angular, abs(q - target))
                # Also check the original interval in occurrence_two's frame,
                # independently of the sign and endpoint conversion in the adapter.
                source = limits["limitSource"]
                value = source["snapshotValue"] + source["axisSign"] * q
                if ((source["sourceMin"] is not None and value < source["sourceMin"] - 1e-7)
                        or (source["sourceMax"] is not None and value > source["sourceMax"] + 1e-7)):
                    hits.append(j["id"])
            if typ == "revolute":
                ref = np.eye(3)[np.argmin(np.abs(axis))]
                ref = ref - axis * (axis @ ref)
                x, y = ra @ ref, rb @ ref
                q = math.atan2(u @ np.cross(x, y), x @ y)
                if j["id"] == drive:
                    angular = max(angular, abs(math.remainder(q - target, math.tau)))
            elif typ == "prismatic":
                q = slide
                if j["id"] == drive:
                    linear = max(linear, abs(q - target))
            else:
                continue
            if ((j["min"] is not None and q < j["min"] - 1e-7)
                    or (j["max"] is not None and q > j["max"] + 1e-7)):
                hits.append(j["id"])
        return float(linear), float(angular), hits
