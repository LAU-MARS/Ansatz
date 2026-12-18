"""Check additional motions of the detached bearing cartridge in sample 07.

Run with the OCCT environment after generating the initial extraction plan.
Positions and offsets use the assembled STEP frame, in mm. The screw model
has a smooth shank. Its full rotational envelope is independent of pitch
and handedness, neither of which is specified by this geometry.
"""

import json
import math

import OCP
from OCP.BOPAlgo import BOPAlgo_COMMON, BOPAlgo_CUT
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopLoc import TopLoc_Location
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf

from check_path import translated
from fit import aligned, boolean, cylinder
from interference import SAMPLE, checked_parts, guarded
from witness import Body


CARTRIDGE = list(range(1, 23))
TRAVEL = 4.  # display stroke, independent of any thread designation


def screw(i, bodies, extraction):
    pin, ring = bodies[i], bodies[2]
    [(axis, shank)] = pin.cylinders
    if shank.high < 0:
        axis = tuple(-x for x in axis)
    center, radius = shank.center, shank.radius
    if shank.inner or not any(
            c.inner and abs(c.radius - radius) < 1e-8 and math.dist(c.center, center) < 1e-8
            and abs(sum(x*y for x, y in zip(direction, axis))) > 1 - 1e-12
            for direction, c in ring.cylinders):
        raise ValueError(f"No matching smooth bore for #{i}")

    # In this frame translation changes only z. Every point stays within
    # the same radius under arbitrary rotation about the screw axis.
    a, b, u, v = aligned(pin.solid, ring.solid, axis, center)
    low, high = u[2], u[5] + TRAVEL
    release = v[5] - low
    if not 0 < release < TRAVEL:
        raise ValueError(f"Unresolved axial travel for #{i}")
    if boolean(a, cylinder(radius, low - 1., high + 1.), BOPAlgo_CUT) is not None:
        raise ValueError(f"#{i} extends beyond the rotational envelope")
    if boolean(b, cylinder(radius, low, high), BOPAlgo_COMMON) is not None:
        raise ValueError(f"Envelope of #{i} intersects the ring")

    # Distance from the *whole* centreline segment minus the envelope
    # radius bounds clearance to the other solids at every intermediate pose.
    def point(z):
        return gp_Pnt(*(x + z*d for x, d in zip(center, axis)))

    line = BRepBuilderAPI_MakeEdge(point(low), point(high)).Edge()
    gaps = {}
    for j, body in bodies.items():
        if i == j:
            continue
        other = body.solid if j in CARTRIDGE else translated(body.solid, extraction, -1.)
        query = BRepExtrema_DistShapeShape(line, other)
        if not query.IsDone() or not math.isfinite(query.Value()):
            raise ValueError(f"Missing envelope distance for #{i} vs #{j}")
        gaps[j] = query.Value() - radius
    # Nominal sliding contact occurs at the bore only. Record the raw
    # deviation there, including a possible sub-micron numerical residual.
    residual = gaps.pop(2)
    if abs(residual) > min(1e-6, ring.tol) or min(gaps.values()) <= 0.:
        raise ValueError(f"Unresolved clearance for #{i}")

    # Independent angular spot checks. The angles test the envelope,
    # and do not imply a measured helical pitch.
    poses = []
    for n, distance in enumerate((0., .1, .5, 1., 1.4, 1.8, 2., TRAVEL)):
        angle = n * .89
        rot = gp_Trsf()
        rot.SetRotation(gp_Ax1(gp_Pnt(*center), gp_Dir(*axis)), angle)
        moved = translated(pin.solid.Moved(TopLoc_Location(rot)), axis, distance)
        result = guarded(moved, ring.solid, 30.)
        if result["status"] != "clear":
            raise ValueError(f"Unresolved pose for #{i} at {distance}: {result}")
        poses.append(dict(distance_mm=distance, angle_rad=angle, **result))
    return dict(ids=[i], axis=axis, center=center, distance=TRAVEL,
                offset=[d * TRAVEL for d in axis], release_mm=release,
                lead_mm=None, hand=None, smooth_bore=2, diameter_mm=2*radius,
                length_mm=u[5]-u[2], radius_mm=radius, axial_span_mm=[low, high],
                rotation="any", nominal_bore_gap_mm=0., bore_residual_mm=residual,
                ring_tolerance_mm=ring.tol, other_clearance_mm=gaps, poses=poses)


def obstructions(bodies):
    """Positive counterexamples to simple axial pulls, not a 6-DOF search."""
    rows = []

    def hit(i, j, dy, point):
        # Test the point in each part's original frame. The same counterexample
        # also blocks the reverse relative displacement of the other part.
        depths = []
        for body, shift in ((bodies[i], dy), (bodies[j], 0.)):
            p = (point[0], point[1] - shift, point[2])
            margin = max(1e-5, 4 * body.tol)
            depth = body.depth(BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex())
            if depth <= margin or not body.contains(p) or not body.interior_rays(p, margin):
                raise ValueError(f"Unconfirmed obstruction #{i} vs #{j} at {dy} mm")
            depths.append(depth)
        rows.append(dict(moving=i, fixed=j, dy_mm=dy, point=point, depth_mm=depths))

    # Both rims of each fastener trap the two cage halves. Check both
    # directions on every instance, including coincident bore surfaces.
    for i in range(12, 19):
        cylinders = [c for _, c in bodies[i].cylinders]
        if sorted(round(c.radius, 6) for c in cylinders) != [.45, .75, .75]:
            raise ValueError(f"Unexpected rivet profile #{i}")
        x, _, z = cylinders[0].center
        r = math.hypot(x, z)
        for sign, cage in ((1, 10), (-1, 11)):
            if not any(c.inner and abs(c.radius - .45) < 1e-6
                       and math.dist(c.center, (x, 0., z)) < 1e-5
                       for _, c in bodies[cage].cylinders):
                raise ValueError(f"Unexpected rivet hole #{i} in #{cage}")
            hit(i, cage, -.125 * sign, (x - .6*z/r, .4375*sign, z + .6*x/r))

    # The seal lip hits the outer race on withdrawal and insertion. The
    # riveted cage hits a ball, and the ball cannot clear either race.
    (x, _, z), _ = bodies[3].spheres[0]
    r = math.hypot(x, z)
    for sign, shield, cage in ((1, 19, 10), (-1, 20, 11)):
        hit(shield, 1, .25*sign, (11.34, 3.46*sign, 0.))
        hit(shield, 1, -.25*sign, (11.3, 2.7*sign, 0.))
        hit(cage, 3, -.2*sign, (x, 2.28*sign, z))
        for race, radius in ((1, 10.9), (2, 7.1)):
            hit(3, race, sign, (radius*x/r, 2.2*sign, radius*z/r))
    return rows


def main():
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    item = next(item for item in items if item["id"] == "07")
    parts, invalid = checked_parts(item)
    plan = json.loads((SAMPLE / "plans/07.json").read_text(encoding="utf-8"))
    if (invalid or len(parts) != 23 or plan["sha256"] != item["sha256"]
            or plan["steps"][0]["ids"] != CARTRIDGE):
        raise ValueError("Expected sample 07 with the bearing extracted from housing #23")
    extraction = plan["steps"][0]["offset"]
    bodies = {i: Body(i, info, solid) for i, (info, solid) in enumerate(parts, 1)}
    rows = obstructions(bodies)
    steps = [screw(i, bodies, extraction) for i in (21, 22)]
    report = dict(id="07", sha256=item["sha256"], ocp=OCP.__version__, after=CARTRIDGE,
                  extraction_offset=extraction, steps=steps, axial_obstructions=rows)
    path = SAMPLE / "threads/07.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)
    print(f"{path}: {len(steps)} screw envelopes, {len(rows)} axial obstructions")


if __name__ == "__main__":
    main()
