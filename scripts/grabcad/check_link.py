"""Verify a pair of linked loops in the motor housing and base of sample 06.

Run with the OCCT environment: python scripts/grabcad/check_link.py
All points use the installed STEP frame (mm). A nonzero signed intersection
count with a spanning rectangle is the linking number of the two loops.
Rigid removal cannot change that integer without the loops intersecting.
This is a diagnostic for these specific solids and does not alter any plan.
"""

import json
import math

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN
from OCP.TopExp import TopExp_Explorer

from interference import SAMPLE, checked_parts, common


EPS = 1e-6
HOUSING = [(27.35, -38., -22.), (27.35, -38., 22.),
           (27.35, -17.3, 22.), (27.35, -17.3, -22.)]
# Counterclockwise viewed from +Z. Its interior is the spanning rectangle.
BASE = [(9., -49., 0.), (45.5, -49., 0.), (45.5, -28.5, 0.), (9., -28.5, 0.)]


def segments(loop):
    return zip(loop, loop[1:] + loop[:1])


def verify_loop(solid, loop):
    classifier = BRepClass3d_SolidClassifier(solid)
    margins = []
    for a, b in segments(loop):
        classifier.Perform(gp_Pnt(*a), EPS)
        if classifier.State() != TopAbs_IN:
            raise ValueError(f"Vertex {a} is not strictly inside")
        edge = BRepBuilderAPI_MakeEdge(gp_Pnt(*a), gp_Pnt(*b)).Edge()
        cut = BRepAlgoAPI_Cut(edge, solid)
        if not cut.IsDone() or TopExp_Explorer(cut.Shape(), TopAbs_EDGE).More():
            raise ValueError(f"Could not verify full segment {a} to {b} inside solid")
        # Distance to a solid would be zero for an internal edge. Test every
        # boundary face to exclude even an isolated contact along the edge.
        faces = TopExp_Explorer(solid, TopAbs_FACE)
        distances = []
        while faces.More():
            check = BRepExtrema_DistShapeShape(edge, faces.Current())
            if not check.IsDone() or not math.isfinite(check.Value()) or check.Value() <= EPS:
                raise ValueError(f"Unresolved boundary clearance on {a} to {b}")
            distances.append(check.Value())
            faces.Next()
        margins.append(min(distances))
    return dict(vertices_mm=loop, edge_clearances_mm=margins, min_clearance_mm=min(margins))


def crossings(loop):
    (x0, y0, z0), (x1, y1, _) = BASE[0], BASE[2]
    for a, b in segments(loop):
        if min(abs(a[2] - z0), abs(b[2] - z0)) <= EPS:
            raise ValueError("Ambiguous vertex in the spanning plane")
        if (a[2] < z0) == (b[2] < z0):
            continue
        t = (z0 - a[2]) / (b[2] - a[2])
        x, y = (a[k] + t * (b[k] - a[k]) for k in (0, 1))
        margin = min(x - x0, x1 - x, y - y0, y1 - y)
        if abs(margin) <= EPS:
            raise ValueError("Ambiguous crossing at the rectangle boundary")
        if margin > 0:
            yield dict(point_mm=[x, y, z0], sign=1 if b[2] > a[2] else -1)


def main():
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    item = next(it for it in items if it["id"] == "06")
    parts, invalid = checked_parts(item)
    housing, base = parts[1][1], parts[4][1]
    if {2, 5}.intersection(invalid) or common(housing, base)["status"] != "clear":
        raise ValueError("Expected valid housing and base without initial overlap")
    loops = {2: verify_loop(housing, HOUSING), 5: verify_loop(base, BASE)}
    hits = list(crossings(HOUSING))
    number = sum(h["sign"] for h in hits)
    if not number:
        raise ValueError("No nonzero linking number established")
    print(json.dumps(dict(id=item["id"], sha256=item["sha256"], loops=loops,
                          crossings=hits, linking_number=number), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
