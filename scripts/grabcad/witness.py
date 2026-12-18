"""Find common interior STEP points missed by, or uncertain in, the audit.

Only positive witnesses are recorded. An empty file ([]) cannot establish
separation. Point classification and distances to boundary shells do not
use the Boolean common. Coordinates, tolerances and distances are in mm.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_Torus
from OCP.IntCurveSurface import IntCurveSurface_In, IntCurveSurface_Out
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.ShapeAnalysis import ShapeAnalysis_ShapeTolerance
from OCP.Standard import Standard_NullObject
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_OUT, TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Lin, gp_Pnt

from axes import Cylinder, LINE_MM, PARALLEL, unit_axis
from interference import SAMPLE, checked_parts


def subshapes(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def features(i, solid):
    result = {}
    spheres, tori = {}, {}
    for shape in subshapes(solid, TopAbs_FACE):
        face = TopoDS.Face_s(shape)
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() == GeomAbs_Sphere:
            s = surf.Sphere()
            spheres[(s.Location().Coord(), s.Radius())] = None
        if surf.GetType() == GeomAbs_Torus:
            t = surf.Torus()
            tori[(t.Location().Coord(), t.Axis().Direction().Coord(),
                  t.MajorRadius(), t.MinorRadius())] = None
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        axis = unit_axis(surf.Cylinder().Axis().Direction().Coord())
        cyl = Cylinder.from_surface(i, axis, face, surf)
        # Split faces on the same support propose the same sample points.
        values = (*axis, *cyl.center, cyl.radius, cyl.low, cyl.high)
        key = (cyl.inner, *(round(v, 8) for v in values))
        result[key] = axis, cyl
    return list(result.values()), list(spheres), list(tori)


class Body:
    def __init__(self, i, info, solid):
        self.box = info
        self.solid = solid
        self.rays = None
        self.failed_lines = 0
        self.tol = max(1e-7, ShapeAnalysis_ShapeTolerance().Tolerance(solid, 1))
        self.classifier = BRepClass3d_SolidClassifier(solid)
        self.classifier.PerformInfinitePoint(self.tol)
        if self.classifier.State() != TopAbs_OUT:
            raise ValueError(f"Unbounded or inverted part {i}")
        self.shells = list(subshapes(solid, TopAbs_SHELL))
        self.cylinders, self.spheres, self.tori = features(i, solid)

    def contains(self, p):
        self.classifier.Perform(gp_Pnt(*p), self.tol)
        return self.classifier.State() == TopAbs_IN

    def depth(self, vertex):
        distances = []
        for shell in self.shells:
            d = BRepExtrema_DistShapeShape(vertex, shell)
            if not d.IsDone() or not math.isfinite(d.Value()):
                return 0.
            distances.append(d.Value())
        return min(distances, default=0.)

    def intersect(self, line, start, end):
        if self.rays is None:
            self.rays = IntCurvesFace_ShapeIntersector()
            self.rays.Load(self.solid, 1e-7)
        try:
            self.rays.Perform(line, start, end)
        except Standard_NullObject:
            # Degenerate cuts through a seam can fail. Reject this sample
            # and discard the intersector rather than using stale hits.
            self.failed_lines += 1
            self.rays = None
        return self.rays

    def spans(self, line):
        extent = math.dist(self.box["min"], self.box["max"]) + 1.
        hits = self.intersect(line, -extent, extent)
        if hits is None or not hits.IsDone():
            return []
        return [(hits.WParameter(i), hits.WParameter(i + 1))
                for i in range(1, hits.NbPnt())
                if hits.Transition(i) == IntCurveSurface_In
                and hits.Transition(i + 1) == IntCurveSurface_Out]

    def interior_rays(self, p, margin):
        # Some imported solids classify external points as IN. Require
        # independent exit/entry sequences all the way out of the box.
        length = math.dist(self.box["min"], self.box["max"]) + 1.
        for direction in ((1, .217, .371), (.483, 1, .183), (.387, .573, 1)):
            for sign in (1, -1):
                line = gp_Lin(gp_Pnt(*p), gp_Dir(*(x * sign for x in direction)))
                hits = self.intersect(line, 0., length)
                if hits is None or not hits.IsDone() or hits.NbPnt() % 2 == 0:
                    return False
                if not hits.WParameter(1) > margin:
                    return False
                for i in range(1, hits.NbPnt() + 1):
                    expected = IntCurveSurface_Out if i % 2 else IntCurveSurface_In
                    if hits.Transition(i) != expected:
                        return False
        return True


def radial_points(a, b, margin):
    for axis, x in a.cylinders:
        for direction, y in b.cylinders:
            if (x.inner == y.inner or math.dist(axis, direction) > PARALLEL
                    or math.dist(x.center, y.center) > LINE_MM):
                continue
            hole, pin = (x, y) if x.inner else (y, x)
            lo, hi = max(x.low, y.low), min(x.high, y.high)
            if pin.radius - hole.radius <= 2*margin or hi - lo <= 2*margin:
                continue
            line = gp_Ax2(gp_Pnt(*x.center), gp_Dir(*axis))
            u, v = line.XDirection().Coord(), line.YDirection().Coord()
            r = (pin.radius + hole.radius) / 2
            for f in (.5, .25, .75):
                t = lo + (hi - lo) * f
                for k in range(12):
                    theta = math.tau * (k + .37) / 12
                    cc, ss = r * math.cos(theta), r * math.sin(theta)
                    yield tuple(x.center[j] + axis[j]*t + u[j]*cc + v[j]*ss
                                for j in range(3))


def radical_inverse(index, base):
    result, factor = 0., 1.
    while index:
        index, digit = divmod(index, base)
        factor /= base
        result += digit * factor
    return result


def ball_points(a, b, margin):
    # A ball can just clip a rounded lip of a cage. The closest point of
    # the torus centreline to the sphere centre gives a candidate section.
    for ball, lip in ((a, b), (b, a)):
        for center, radius in ball.spheres:
            for origin, axis, major, minor in lip.tori:
                v = [x - y for x, y in zip(center, origin)]
                height = sum(x * y for x, y in zip(v, axis))
                radial = [x - height * y for x, y in zip(v, axis)]
                length = math.hypot(*radial)
                if length <= margin:
                    continue
                q = [x + major * y / length for x, y in zip(origin, radial)]
                distance = math.dist(center, q)
                if not abs(radius - minor) < distance < radius + minor - 2 * margin:
                    continue
                t = (radius + distance - minor) / (2 * distance)
                yield tuple(x + t * (y - x) for x, y in zip(center, q))


def section_points(a, b, box, samples, margin):
    # Lines through a low-discrepancy sample of each projection can
    # detect very thin intersections that a grid of points would miss.
    for n in range(samples + 3):
        k = n % 3
        index = n // 3
        fractions = [.5, .5, .5]
        if index:
            fractions[(k + 1) % 3] = radical_inverse(index, 2)
            fractions[(k + 2) % 3] = radical_inverse(index, 3)
        p = tuple(lo + (hi - lo) * f for (lo, hi), f in zip(box, fractions))
        line = gp_Lin(gp_Pnt(*p), gp_Dir(*(int(k == i) for i in range(3))))
        first = a.spans(line)
        if not first:
            continue
        for l2, h2 in b.spans(line):
            for l1, h1 in first:
                lo, hi = max(l1, l2), min(h1, h2)
                if hi - lo > 2*margin:
                    yield (*p[:k], p[k] + (lo + hi) / 2, *p[k+1:])


def find(a, b, samples):
    margin = max(1e-5, 4 * max(a.tol, b.tol))
    box = [(max(a.box["min"][k], b.box["min"][k]),
            min(a.box["max"][k], b.box["max"][k])) for k in range(3)]
    if any(hi - lo <= 2*margin for lo, hi in box):
        return None
    for method, points in (("coaxial", radial_points(a, b, margin)),
                           ("sphere-torus", ball_points(a, b, margin)),
                           ("section", section_points(a, b, box, samples, margin))):
        for p in points:
            if not all(lo + margin < x < hi - margin for x, (lo, hi) in zip(p, box)):
                continue
            if not (a.contains(p) and b.contains(p)):
                continue
            if not all(body.contains((*p[:k], p[k] + delta, *p[k+1:]))
                       for k in range(3) for delta in (-margin, margin) for body in (a, b)):
                continue
            if not all(body.interior_rays(p, margin) for body in (a, b)):
                continue
            vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()
            depths = [a.depth(vertex), b.depth(vertex)]
            if min(depths) > margin:
                return dict(point=p, method=method, depth_mm=depths, rays_per_body=6,
                            tolerance_mm=[a.tol, b.tol], margin_mm=margin)
    return None


def check(item, output, samples):
    code = item["id"]
    audit = json.loads((SAMPLE / "audit" / f"{code}.json").read_text(encoding="utf-8"))
    parts, invalid = checked_parts(item)
    if audit["id"] != code or audit["sha256"] != item["sha256"] or invalid:
        raise ValueError(f"Invalid input or stale audit for {code}")
    bodies = {i: Body(i, info, solid) for i, (info, solid) in enumerate(parts, 1)}
    witnesses = []
    for pair in audit["pairs"]:
        status = pair["status"]
        if status not in ("clear", "uncertain"):
            continue
        i, j = pair["a"], pair["b"]
        result = find(bodies[i], bodies[j], samples if status == "clear" else 4*samples)
        if result:
            witnesses.append(dict(a=i, b=j, audit=status, sha256=item["sha256"], **result))
            print(code, i, j, status, result["method"], result["depth_mm"], flush=True)
    tmp = output / f"{code}.tmp"
    tmp.write_text(json.dumps(witnesses, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output / f"{code}.json")
    print(code, len(witnesses), "witnesses, skipped lines",
          sum(body.failed_lines for body in bodies.values()), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=SAMPLE / "witness")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--samples", type=int, default=128, help="Halton lines per clear pair")
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    items = {item["id"]: item for item in items}
    codes = sorted(set(args.ids or items), key=lambda c: (-items[c]["solid_count"], c))
    args.output.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.workers) as pool:
        tasks = [pool.submit(check, items[c], args.output, args.samples) for c in codes]
        for task in tasks:
            task.result()
