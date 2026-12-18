"""Check detached exhaust fittings in sample 08 directly on the STEP solids.

Run with OCCT: python scripts/grabcad/exhaust.py
A plane perpendicular to the exit axis supports each pipe and its fitting
on opposite sides. The clearance increases throughout positive travel.
The flange witnesses rule out the supplied straight directions only.
All coordinates precede the common translation of each detached group.
"""

import json
import math

import OCP
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt

from check_path import translated
from fit import aligned
from interference import SAMPLE, bounds, checked_parts, common
from witness import Body, subshapes


PORT = 3
# pipe, flange, spring bracket, fitting
GROUPS = [(2, 4, 18, 25), (3, 27, 22, 24)]


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def cap(solid, sign):
    """Locate the outward facing planar end in the axis-aligned frame."""
    end = bounds(solid)[5 if sign > 0 else 2]
    candidates = []
    for raw in subshapes(solid, TopAbs_FACE):
        face = TopoDS.Face_s(raw)
        surface = BRepAdaptor_Surface(face, True)
        if surface.GetType() == GeomAbs_Plane:
            plane = surface.Plane()
            z = plane.Location().Z()
            normal = plane.Axis().Direction().Z()
            if (face.Orientation() == TopAbs_REVERSED) == plane.Direct():
                normal = -normal
            # The loose search window accommodates spline trim bounds.
            # The independent Boolean below tests the actual support plane.
            if sign * normal > 1 - 1e-12 and abs(end - z) < .001:
                candidates.append(z)
    require(len(candidates) == 1, "Expected one pipe end plane")
    return candidates[0]


def wrong_side(solid, plane, upper):
    x, y, z, xmax, ymax, zmax = bounds(solid)
    lo, hi = (plane, zmax + 1.) if upper else (z - 1., plane)
    box = BRepPrimAPI_MakeBox(gp_Pnt(x - 1., y - 1., lo), gp_Pnt(xmax + 1., ymax + 1., hi))
    result = common(solid, box.Shape())
    require(result["status"] == "clear", f"Unverified separating plane: {result}")
    return result


def exit_step(solids, group, axis):
    pipe, flange, bracket, fitting = group
    local = {i: aligned(solids[i], solids[i], axis, (0., 0., 0.))[0] for i in group}
    a, b = cap(local[pipe], 1), cap(local[fitting], -1)
    require(abs(a - b) < 1e-9, "Mating planes differ")
    plane = (a + b) / 2
    support = dict(plane_mm=plane, pipe_above=wrong_side(local[pipe], plane, True),
                   fitting_below=wrong_side(local[fitting], plane, False))
    tail, tip = bounds(local[fitting])[2::3]
    gaps = {i: tail - bounds(local[i])[5] for i in (flange, bracket)}
    require(min(gaps.values()) > 0, "Another part extends past the fitting")
    distance = tip - tail + 1.
    checks = []
    for d in (0., .01, 1., distance / 2, distance):
        moved = translated(solids[fitting], axis, d)
        for other in (pipe, flange, bracket):
            result = common(moved, solids[other])
            require(result["status"] == "clear", f"Fitting {fitting} vs {other}: {result}")
            checks.append(dict(id=other, distance=d, **result))
    return dict(ids=[fitting], group=sorted(group), axis=axis, direction=PORT, distance=distance,
                offset=[d * distance for d in axis], support=support, initial_gaps_mm=gaps,
                checks=checks, verified=True, detached_only=True)


def bore_center(flange, axis):
    for raw in subshapes(flange, TopAbs_FACE):
        face = TopoDS.Face_s(raw)
        surface = BRepAdaptor_Surface(face, True)
        if surface.GetType() != GeomAbs_Cylinder:
            continue
        cyl = surface.Cylinder()
        if abs(cyl.Radius() - 22.5) > 1e-8:
            continue
        v = cyl.Axis().Direction().Coord()
        require(abs(sum(x*y for x, y in zip(axis, v))) > 1 - 1e-12, "Off-axis flange bore")
        t = (surface.FirstVParameter() + surface.LastVParameter()) / 2
        return [x + y*t for x, y in zip(cyl.Location().Coord(), v)]
    raise ValueError("Missing 45 mm flange bore")


def side_hit(ring, tube, center, axis, direction):
    # Take a point just outside the bore, on the side that moves inward.
    # Prove it is in the flange before moving and in the pipe afterwards.
    axial = sum(x*y for x, y in zip(axis, direction))
    radial = [x - axial*y for x, y in zip(direction, axis)]
    point = [x - 22.9*y/math.hypot(*radial) for x, y in zip(center, radial)]
    distance = 2.5
    target = [x + distance*y for x, y in zip(point, direction)]
    margin = max(1e-5, 4 * max(ring.tol, tube.tol))
    depths = []
    for body, p in ((ring, point), (tube, target)):
        depth = body.depth(BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex())
        require(depth > margin and body.contains(p) and body.interior_rays(p, margin),
                f"Unverified flange obstruction at {p}")
        depths.append(depth)
    return dict(distance=distance, start_mm=point, point_mm=target, depth_mm=depths,
                margin_mm=margin)


def flange_hits(parts, group, axes):
    pipe, flange, bracket, _ = group
    tube, ring = Body(pipe, *parts[pipe-1]), Body(flange, *parts[flange-1])
    axis = axes[PORT]
    center = bore_center(ring.solid, axis)
    hits = []
    for k, candidate in enumerate(axes):
        for sign in (1, -1):
            direction = [x * sign for x in candidate]
            if k == PORT:
                blocker, distance = (pipe, 1.) if sign > 0 else (bracket, 16.)
                result = common(translated(ring.solid, direction, distance), parts[blocker-1][1])
                require(result["status"] == "overlap", f"Unverified axial block: {result}")
                hit = dict(distance=distance, **result)
            else:
                blocker = pipe
                hit = side_hit(ring, tube, center, axis, direction)
            hits.append(dict(direction=k, sign=sign, axis=direction, blocker=blocker, **hit))
    return dict(id=flange, hits=hits)


def verify(item, axes):
    parts, invalid = checked_parts(item)
    require(not invalid and all(abs(math.hypot(*v) - 1.) <= 1e-10 for v in axes),
            "Invalid exhaust geometry or axes")
    solids = {i: s for i, (_, s) in enumerate(parts, 1)}
    steps = [exit_step(solids, group, axes[PORT]) for group in GROUPS]
    blocked = [flange_hits(parts, group, axes) for group in GROUPS]
    return dict(id=item["id"], sha256=item["sha256"], ocp=OCP.__version__,
                steps=steps, blocked_flanges=blocked)


if __name__ == "__main__":
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    directions = json.loads((SAMPLE / "axes/08.json").read_text(encoding="utf-8"))
    report = verify(next(it for it in items if it["id"] == "08"), [d["axis"] for d in directions])
    output = SAMPLE / "threads/08.json"
    output.parent.mkdir(exist_ok=True)
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output)
    print(output)
