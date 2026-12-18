"""Verify the continuous -Z exit of shell 1 relative to shell 2 in sample 17.

The two seam profiles g(x) and h(y) are piecewise linear. OCCT solid
intersections test the full domain of both parts against z = min(g(x), h(y)).
Part 1 stays below the surface and part 2 stays above. Translating part 1
downward only increases their separation along each vertical line.

Run with the OCCT environment: python scripts/grabcad/check_separator.py
The output uses the equivalent +Z motion of part 2 in the direction graph.
This witness applies only to that pair and depends on OCCT tolerances.
"""

import json
import math

import OCP
from OCP.BOPAlgo import BOPAlgo_BOP, BOPAlgo_COMMON
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.GeomAbs import GeomAbs_Plane
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from interference import SAMPLE, checked_parts, common, volume


DOMAIN = ((-240., -120.), (-40., 90.), (0., 600.))
# Opposing seam faces give the same planes on each solid. Each line is
# written as (slope, intercept) in the corresponding vertical section.
X_LINES = [(-1., -66.78332831336479), (1., 348.1804726826783)]
Y_LINES = [(-7.04444185112868, 196.65119980021632),
           (0., 98.37624171431426), (7.04444185112868, -211.2319719054482)]


def verify_planes(solid, sign):
    """Match both the equations and outward normals of the five seam planes."""
    planes = []
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        surface = BRepAdaptor_Surface(face, True)
        if surface.GetType() != GeomAbs_Plane:
            continue
        plane = surface.Plane()
        a, b, c = plane.Axis().Direction().Coord()
        if (face.Orientation() == TopAbs_REVERSED) == plane.Direct():
            a, b, c = -a, -b, -c
        if sign * c > 1e-8:
            x, y, z = plane.Location().Coord()
            planes.append((-a / c, -b / c, z + (a*x + b*y) / c))
    for line in [(m, 0., t) for m, t in X_LINES] + [(0., m, t) for m, t in Y_LINES]:
        if not any(math.dist(line, actual) < 1e-9 for actual in planes):
            raise ValueError(f"Missing mating plane {line}")


def profile(lines, span):
    points = [span[0]]
    for (a, b), (c, d) in zip(lines, lines[1:]):
        points.append((d - b) / (a - c))
    points.append(span[1])
    if any(x >= y for x, y in zip(points, points[1:])):
        raise ValueError("Unordered seam coordinates")
    return [(x, max(m*x + t for m, t in lines)) for x in points]


def validate(shape):
    solids = TopExp_Explorer(shape, TopAbs_SOLID)
    if not solids.More() or not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Invalid separator volume")
    solids.Next()
    mass, error = volume(shape)
    if solids.More() or not (0 < mass < math.inf and error <= 1e-5):
        raise ValueError("Expected one positive separator volume")
    return shape


def prism(k, points, cap):
    # Extend beyond the transverse limits so the Boolean cuts never need
    # to resolve coincident side walls at the domain boundary.
    lo, hi = DOMAIN[1-k]
    wire = BRepBuilderAPI_MakePolygon()
    for x, z in points + [(points[-1][0], cap), (points[0][0], cap)]:
        wire.Add(gp_Pnt(x, lo-1., z) if k == 0 else gp_Pnt(lo-1., x, z))
    wire.Close()
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    width = hi - lo + 2.
    vector = gp_Vec(0., width, 0.) if k == 0 else gp_Vec(width, 0., 0.)
    return validate(BRepPrimAPI_MakePrism(face, vector).Shape())


def intersect(a, b):
    op = BOPAlgo_BOP()
    op.SetOperation(BOPAlgo_COMMON)
    op.SetNonDestructive(True)
    op.AddArgument(a)
    op.AddTool(b)
    op.Perform()
    if op.HasErrors() or op.HasWarnings():
        raise ValueError("Unresolved separator intersection")
    return validate(op.Shape())


def verify(item):
    parts, invalid = checked_parts(item)
    if {1, 2}.intersection(invalid):
        raise ValueError("Invalid shell geometry")
    for (info, solid), sign in zip(parts[:2], (1, -1), strict=True):
        for k, (lo, hi) in enumerate(DOMAIN):
            if not lo < info["min"][k] < info["max"][k] < hi:
                raise ValueError("Shell outside witness domain")
        verify_planes(solid, sign)
    lower, upper = parts[0][1], parts[1][1]
    g, h = profile(X_LINES, DOMAIN[0]), profile(Y_LINES, DOMAIN[1])
    bottom, top = DOMAIN[2]
    if not all(bottom < z < top for _, z in g + h):
        raise ValueError("Seam outside witness domain")
    below = intersect(prism(0, g, bottom), prism(1, h, bottom))
    checks = dict(initial=common(lower, upper),
                  lower_above_g=common(lower, prism(0, g, top)),
                  lower_above_h=common(lower, prism(1, h, top)),
                  upper_below_both=common(upper, below))
    if any(row["status"] != "clear" for row in checks.values()):
        raise ValueError(f"Unverified separation: {checks}")
    return dict(direction=2, axis=[0, 0, 1], a=2, b=1, sha256=item["sha256"],
                method="piecewise_planar", ocp=OCP.__version__, domain_mm=DOMAIN,
                x_profile_mm=g, y_profile_mm=h, checks=checks)


if __name__ == "__main__":
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    item = next(it for it in items if it["id"] == "17")
    axes = json.loads((SAMPLE / "axes/17.json").read_text(encoding="utf-8"))
    witness = verify(item)
    if axes[witness["direction"]]["axis"] != witness["axis"]:
        raise ValueError("Expected the third direction to be +Z")
    output = SAMPLE / "separators.json"
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps({"17": [witness]}, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output)
    print(output)
