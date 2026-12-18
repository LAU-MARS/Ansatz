"""Discharge individual axial mesh blockers using analytic STEP cylinders.

For an edge a -> b along +n, a point from a can meet a point from b only
if both original axial coordinates lie in [min(a), max(b)]. Translation
preserves distance to the line. Separate the pin and sleeve using a
cylinder (or annular cylinder) in this slab. Check any protrusions
separately, using a box containing their entire relative sweep.
For end-to-end features, clip one part to the slab and exclude the
other part from the entire resulting projected rectangle in the slab.
This is a sufficient check at OCCT precision. It permits sliding contact
but does not model thread engagement, pressure, friction or rotation.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import math

from OCP.BOPAlgo import BOPAlgo_BOP, BOPAlgo_COMMON, BOPAlgo_CUT
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.gp import gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf

from axes import extract
from export_meshes import SAMPLE, leaves
from interference import bounds


def boolean(a, b, operation):
    algo = BOPAlgo_BOP()
    algo.SetOperation(operation)
    algo.SetRunParallel(False)
    algo.SetNonDestructive(True)
    algo.AddArgument(a)
    algo.AddTool(b)
    algo.Perform()
    if algo.HasErrors() or algo.HasWarnings():
        raise ValueError("OCCT boolean failed or reported warnings")
    shape = algo.Shape()
    if shape.IsNull() or not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Invalid boolean result")
    if TopExp_Explorer(shape, TopAbs_SOLID).More():
        return shape
    if shape.NbChildren():
        raise ValueError("Unexpected non-solid result")
    return None


def cylinder(radius, low, high):
    line = gp_Ax2(gp_Pnt(0, 0, low), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(line, radius, high - low).Shape()


def aligned(a, b, axis, center):
    # Move both solids into a common frame with the candidate line along +Z.
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(gp_Pnt(*center), gp_Dir(*axis)))
    loc = TopLoc_Location(trsf)
    a, b = a.Moved(loc), b.Moved(loc)
    u, v = bounds(a), bounds(b)
    if not all(map(math.isfinite, u + v)):
        raise ValueError("Nonfinite shape bounds")
    return a, b, u, v


def projected(a, b, axis, i, j):
    # XY is invariant along the sweep. A remote boss can overlap in Z
    # while remaining entirely outside the other part's XY projection.
    a, b, u, v = aligned(a, b, axis, (0., 0., 0.))
    low, high = u[2], v[5]
    if low >= high:
        return dict(method="axial_bounds", gap=low-high)
    for first, second, limits, part in ((a, b, u, i), (b, a, v, j)):
        slab = BRepPrimAPI_MakeBox(gp_Pnt(limits[0]-1, limits[1]-1, low),
                                   gp_Pnt(limits[3]+1, limits[4]+1, high)).Shape()
        clip = boolean(first, slab, BOPAlgo_COMMON)
        if clip is None:
            return None
        x, y, _, xmax, ymax, _ = bounds(clip)
        box = BRepPrimAPI_MakeBox(gp_Pnt(x, y, low), gp_Pnt(xmax, ymax, high)).Shape()
        if boolean(second, box, BOPAlgo_COMMON) is None:
            return dict(method="slab_projection", clipped=part, slab=[low, high],
                        box=[x, y, low, xmax, ymax, high])
    return None


def separated(a, b, axis, center, radius, a_inside, inner=0.):
    a, b, u, v = aligned(a, b, axis, center)
    low, high = u[2], v[5]
    if low >= high:
        return None
    pin, sleeve = (a, b) if a_inside else (b, a)
    # For concentric inner and outer fits, the pin is an annulus. Its
    # inside must clear the central column over the full relevant slab.
    bore = cylinder(radius, low, high)
    if inner:
        if boolean(pin, cylinder(inner, low, high), BOPAlgo_COMMON) is not None:
            return None
        bore = boolean(bore, cylinder(inner, low - 1., high + 1.), BOPAlgo_CUT)
        if bore is None:
            return None
    if boolean(sleeve, bore, BOPAlgo_COMMON) is not None:
        return None

    # Cut a cylinder extending past both ends of the pin.
    start, end = min(u[2], v[2]) - 1., max(u[5], v[5]) + 1.
    excess = boolean(pin, cylinder(radius, start, end), BOPAlgo_CUT)
    proof = dict(slab=[low, high])
    if inner:
        proof["inner_radius"] = inner
    if excess is not None:
        # The head of a pin can be beyond the *local* end of a bore even
        # when a distant bracket enlarges the sleeve's global axial span.
        x, y, z, xmax, ymax, top = bounds(excess)
        lower, upper = (z, high) if a_inside else (low, top)
        if lower < upper:
            # A coincident shoulder can leave an interval too thin for
            # MakeBox. Test the excess against the entire original slab.
            if upper - lower < 1e-5:
                slab = BRepPrimAPI_MakeBox(gp_Pnt(x-1, y-1, low),
                                           gp_Pnt(xmax+1, ymax+1, high)).Shape()
                return proof if boolean(excess, slab, BOPAlgo_COMMON) is None else None
            swept = BRepPrimAPI_MakeBox(gp_Pnt(x, y, lower), gp_Pnt(xmax, ymax, upper)).Shape()
            if boolean(sleeve, swept, BOPAlgo_COMMON) is not None:
                return None
            proof["swept_box"] = [x, y, lower, xmax, ymax, upper]
    return proof


def separators(group, a, b):
    first = [c for c in group.cylinders if c.part == a]
    second = [c for c in group.cylinders if c.part == b]
    for x in first:
        for y in second:
            if not x.matches(y):
                continue
            pin, sleeve = (x, y) if y.inner else (y, x)
            if pin.radius > sleeve.radius + 1e-8:
                continue
            yield pin.center, (pin.radius + sleeve.radius) / 2, pin.part == a


def export(code):
    def read(folder):
        return json.loads((SAMPLE / folder / f"{code}.json").read_text(encoding="utf-8"))

    audit, parts, axes, edges = map(read, ("audit", "parts", "axes", "edges"))
    step = SAMPLE / "step" / f"{code}.step"
    if audit["sha256"] != sha256(step.read_bytes()).hexdigest():
        raise ValueError(f"{code} audit source mismatch")
    if (audit["id"] != code or audit["part_count"] != len(parts) or audit["invalid_parts"]
            or any(p["id"] != i for i, p in enumerate(parts, 1))):
        raise ValueError(f"{code} invalid audit or part IDs")
    groups = extract(step, parts)
    if json.loads(json.dumps([g.record() for g in groups])) != axes:
        raise ValueError(f"{code} axis order mismatch")
    solids = {i: solid for i, (_, solid) in enumerate(leaves(step), 1)}
    clear = {(p["a"], p["b"]) for p in audit["pairs"] if p["status"] == "clear"}
    fits, attempted, errors = [], 0, 0
    for direction, (group, obstacles) in enumerate(zip(groups, edges, strict=True)):
        # End matching is only a search heuristic. It never changes the
        # clipping extent or the tolerance of a separation test.
        ends = {(x.part, y.part) for x in group.cylinders for y in group.cylinders
                if x.part != y.part and abs(x.low - y.high) < 1e-5
                and math.dist(x.center, y.center) < 1e-5}
        for a, b in obstacles:
            pair = (min(a, b), max(a, b))
            if pair not in clear:
                continue
            if pair not in group.pairs:
                if (a, b) in ends:
                    attempted += 1
                    try:
                        proof = projected(solids[a], solids[b], group.axis, a, b)
                    except Exception:
                        errors += 1
                        continue
                    if proof:
                        fits.append(dict(direction=direction, a=a, b=b, **proof))
                continue
            simple = sorted(set(separators(group, a, b)))
            tests = [(c, r, side, 0.) for c, r, side in simple]
            tests.extend((c, r, side, inner) for c, r, side in simple
                         for d, inner, other in simple if side != other
                         and math.dist(c, d) < 1e-7 and inner < r)
            attempted += bool(tests)
            for center, radius, a_inside, inner in tests:
                try:
                    proof = separated(solids[a], solids[b], group.axis, center, radius,
                                      a_inside, inner)
                except Exception:
                    errors += 1
                    continue
                if proof:
                    fits.append(dict(direction=direction, a=a, b=b, radius=radius,
                                     center=center, inside=a if a_inside else b, **proof))
                    break
    output = SAMPLE / "fit" / f"{code}.json"
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps(fits, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(output)
    print(code, len(fits), "/", attempted, "errors", errors,
          [(r["a"], r["b"]) for r in fits], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    (SAMPLE / "fit").mkdir(exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        list(pool.map(export, args.ids or [i["id"] for i in items]))
