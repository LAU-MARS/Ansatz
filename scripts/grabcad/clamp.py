"""Check a one-turn adjustment of the removed 3/4/11 clamp unit in sample 10.

Run with OCCT: python scripts/grabcad/clamp.py
The STEP shank and bore are smooth cylinders. A +1 mm example travel per
turn is a display choice. No screw lead, friction or elastic fit is inferred.
Both moving parts advance together. Only the screw spins about its axis.
The checks are in installed coordinates and remain valid under a common
translation of the detached unit. They do not release the captured ball.
"""

import json
import math

import OCP
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_OUT, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf

from check_path import translated
from interference import SAMPLE, bounds, checked_parts, common


Z = (0., 0., 1.)
TRAVEL = 1.
TOL = 1e-8  # Equality of analytic axes, radii and centers in the STEP file.


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def faces(solid):
    it = TopExp_Explorer(solid, TopAbs_FACE)
    while it.More():
        face = TopoDS.Face_s(it.Current())
        it.Next()
        yield face, BRepAdaptor_Surface(face, True), bounds(face)


def inner(face, feature):
    return (face.Orientation() == TopAbs_REVERSED) == feature.Direct()


def coaxial(feature, center):
    return (math.dist(feature.Location().Coord()[:2], center[:2]) <= TOL
            and math.hypot(*feature.Axis().Direction().Coord()[:2]) <= TOL)


def rim(face, center, radius):
    edges = TopExp_Explorer(face, TopAbs_EDGE)
    radii = []
    while edges.More():
        curve = BRepAdaptor_Curve(TopoDS.Edge_s(edges.Current()))
        edges.Next()
        require(curve.GetType() == GeomAbs_Circle, "Unexpected socket lip profile")
        circle = curve.Circle()
        require(coaxial(circle, center), "Off-axis lip")
        radii.append(circle.Radius())
    height = bounds(face)[2] - center[2]
    require(0 < height < radius and abs(math.hypot(min(radii), height) - radius) <= TOL,
            "Lip does not capture the ball beyond its equator")
    return dict(mouth_radius_mm=min(radii), lip_radius_mm=max(radii), lip_height_mm=height)


def socket(screw, pad):
    # In the entire axial region occupied by the pad the screw's only
    # boundary is a spherical cap. Rotating the screw leaves that sphere
    # invariant. Both parts receive exactly the same axial displacement.
    top = bounds(pad)[5]
    cap = [(f, s) for f, s, box in faces(screw) if box[2] <= top]
    require(cap and all(s.GetType() == GeomAbs_Sphere for _, s in cap),
            "Non-spherical screw feature reaches the pad")
    ball = cap[0][1].Sphere()
    center, radius = ball.Location().Coord(), ball.Radius()
    point = gp_Pnt(*center)
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    require(BRepClass3d_SolidClassifier(pad, point, TOL).State() == TopAbs_OUT,
            "Ball center is inside the pad")

    def check_sphere(face, surf, concave):
        sphere = surf.Sphere()
        require(inner(face, sphere) == concave
                and math.dist(sphere.Location().Coord(), center) <= TOL
                and abs(sphere.Radius() - radius) <= TOL, "Mismatched spherical contact")

    for face, surf in cap:
        check_sphere(face, surf, False)
    concave, distances, lips = 0, [], []
    for face, surf, box in faces(pad):
        if surf.GetType() == GeomAbs_Sphere:
            check_sphere(face, surf, True)
            concave += 1
            continue
        # With the center outside, the open ball cannot enter the pad
        # without first meeting a boundary point at less than its radius.
        distance = BRepExtrema_DistShapeShape(vertex, face)
        require(distance.IsDone() and radius - TOL <= distance.Value() < math.inf,
                "A non-spherical pad face enters the ball")
        distances.append(distance.Value())
        if surf.GetType() == GeomAbs_Plane and abs(box[2] - top) <= 1e-6:
            lips.append(rim(face, center, radius))
    require(concave and len(lips) == 1, "Expected a socket and one annular mouth")
    return center, dict(radius_mm=radius, ball_faces=len(cap), socket_faces=concave,
                        other_faces_min_distance_mm=min(distances), **lips[0])


def bore(jaw, screw, center):
    low, high = bounds(jaw)[2::3]
    # For every t in [0, 1], material reaching the jaw must originate in
    # this slab. Its entire outer boundary is the same coaxial cylinder.
    slab = (low - TRAVEL, high)
    wall = [(f, s, b) for f, s, b in faces(screw) if b[5] >= slab[0] and b[2] <= slab[1]]
    require(wall and all(s.GetType() == GeomAbs_Cylinder for _, s, _ in wall),
            "A non-cylindrical screw surface reaches the jaw")
    radius = wall[0][1].Cylinder().Radius()
    for face, surf, box in wall:
        shaft = surf.Cylinder()
        require(not inner(face, shaft) and coaxial(shaft, center)
                and abs(shaft.Radius() - radius) <= TOL and box[2] < slab[0] and box[5] > slab[1],
                "The screw does not have a smooth cylindrical envelope")
    cylinders = [s.Cylinder() for f, s, _ in faces(jaw)
                 if s.GetType() == GeomAbs_Cylinder and inner(f, s.Cylinder())
                 and coaxial(s.Cylinder(), center)]
    require(cylinders and all(abs(c.Radius() - radius) <= TOL for c in cylinders),
            "Bore and shaft differ")
    line = gp_Ax2(gp_Pnt(center[0], center[1], low - 1.), gp_Dir(*Z))
    envelope = BRepPrimAPI_MakeCylinder(line, radius, high - low + 2.).Shape()
    result = common(envelope, jaw)
    require(result["status"] == "clear", f"Unverified bore envelope {result}")
    return dict(radius_mm=radius, jaw_z_mm=[low, high], screw_slab_mm=slab,
                shoulder_z_mm=min(b[5] for _, _, b in wall), envelope_check=result)


def frames(jaw, screw, pad, center):
    axis = gp_Ax1(gp_Pnt(*center), gp_Dir(*Z))
    for i in range(9):
        t = i / 8
        tr = gp_Trsf()
        tr.SetRotation(axis, math.tau * t)
        rod = translated(screw.Moved(TopLoc_Location(tr)), Z, TRAVEL * t)
        disk = translated(pad, Z, TRAVEL * t)
        a, b, c = common(jaw, rod), common(jaw, disk), common(rod, disk)
        require(a["status"] == b["status"] == "clear", f"Jaw contact at {t}")
        # Record the known coincidence warning. The independent spherical
        # envelope above establishes contact even when the Boolean cannot.
        require(c["status"] == "clear" or (c["status"] == "uncertain"
                and c["volume_mm3"] == 0 and c.get("reason") == "BOPAlgo_AlertUnableToOrientTheShape"),
                f"Unexpected screw/pad result at {t}: {c}")
        yield dict(t=t, jaw_screw=a, jaw_pad=b, screw_pad=c)


def verify(item):
    parts, invalid = checked_parts(item)
    require(not {3, 4, 11}.intersection(invalid), "Invalid clamp geometry")
    jaw, screw, pad = [parts[i-1][1] for i in (3, 4, 11)]
    center, ball = socket(screw, pad)
    shaft = bore(jaw, screw, center)
    # Axial stops with the pad kept level. Confirm both by advancing
    # 0.01 mm beyond contact. The shaft head and pad cannot pass the bore.
    low, high = shaft["jaw_z_mm"]
    stops = [high - shaft["shoulder_z_mm"], low - bounds(pad)[5]]
    require(stops[0] < 0 < TRAVEL < stops[1], "Demo runs into an axial stop")
    controls = dict(shoulder=common(jaw, translated(screw, Z, stops[0] - .01)),
                    lip=common(jaw, translated(pad, Z, stops[1] + .01)),
                    pad_held=common(translated(screw, Z, TRAVEL), pad))
    require(all(c["status"] == "overlap" for c in controls.values()), f"Unresolved stops {controls}")
    checks = list(frames(jaw, screw, pad, center))
    return dict(id=item["id"], sha256=item["sha256"], ocp=OCP.__version__,
                jaw=3, screw=4, pad=11, origin=center, axis=Z, lead_mm_per_turn=None,
                fully_separable=False, travel_mm=stops, bore=shaft, socket=ball, checks=checks,
                controls=controls, analytic_tolerance_mm=TOL,
                demo=dict(ids=[4, 11], rotating_ids=[4], offset=[0., 0., TRAVEL], turns=1,
                          example_lead_mm_per_turn=TRAVEL, verified=True, detached_only=True,
                          min_jaw_pad_gap_mm=stops[1] - TRAVEL))


if __name__ == "__main__":
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    report = verify(next(it for it in items if it["id"] == "10"))
    output = SAMPLE / "threads/10.json"
    output.parent.mkdir(exist_ok=True)
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output)
    print(output)
