"""Conditional screw motion for the frozen GrabCAD 16 die, in mm.

The STEP contains plain cylinders, not thread faces. The right-handed,
single-start leads below are hypotheses. Keep the source interference
audit intact. Exempt only the matching hole and only inside the nominal
thread cylinder. Every other part must clear a full rotational envelope
extended along the entire extraction. No tooling or elastic motion.
"""

from hashlib import sha256
import json
import math

from OCP.BOPAlgo import BOPAlgo_COMMON, BOPAlgo_CUT, BOPAlgo_FUSE
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeTorus
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from axes import Cylinder
from export_meshes import SAMPLE, leaves
from fit import boolean
from interference import bounds, volume


CODE = "16"
Y = (0., 1., 0.)
# Assembly-specific IDs and identification checks. The pitch is assumed.
# IDs, name evidence, mate, shank length, diameter, tap-drill diameter, lead
FAMILIES = (
    (range(12, 16), "SC GOST 11738", 5, 25, 8, 6.8, 1.25),
    (range(16, 19), "SC GOST 11738", 5, 20, 8, 6.8, 1.25),
    (range(23, 27), "Sp Sc 18787", 4, None, 6, 5., 1.),
)


def y_cylinders(i, solid):
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        direction = surf.Cylinder().Axis().Direction().Coord()
        if math.hypot(direction[0], direction[2]) < 1e-9:
            yield Cylinder.from_surface(i, Y, face, surf)


def feature(cylinders, inner, radius, center=None):
    matches = [c for c in cylinders if c.inner == inner and abs(c.radius - radius) < 1e-7
               and (center is None or math.dist(center, c.center) < 1e-7)]
    if len(matches) != 1:
        raise ValueError(f"Expected a unique Y cylinder, radius {radius}, center {center}")
    return matches[0]


def tube(center, sign, start, end, radius):
    x, _, z = center
    base = gp_Ax2(gp_Pnt(x, sign * start, z), gp_Dir(0, sign, 0))
    return BRepPrimAPI_MakeCylinder(base, radius, end - start).Shape()


def span(box, sign):
    return (box[1], box[4]) if sign > 0 else (-box[4], -box[1])


def end_plane(solid, sign):
    # STEP bounds can include a 1e-7 mm modelling margin. Recover the
    # supporting plane when the screw tip, head or plate is flat.
    limit = span(bounds(solid), sign)[1]
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() == GeomAbs_Plane:
            plane = surf.Plane()
            normal = plane.Axis().Direction().Coord()
            value = sign * plane.Location().Y()
            if math.hypot(normal[0], normal[2]) < 1e-9 and abs(limit - value) < 2e-7:
                return value
    raise ValueError("No supporting end plane")


def fillet_tool(center, sign, bands):
    # The special guide screw has a quarter-round under the head. The
    # concave profile r(z) = R - sqrt(f² - (z-z0)²) increases toward
    # the head. Its sweep stays inside this starting profile until the
    # leading end of the head envelope, which covers all later positions.
    start, stop = bands[1][1], bands[2][0]
    minor = stop - start
    major = bands[1][2] + minor
    if abs(minor - .6) > 1e-7 or major > bands[2][2]:
        raise ValueError("Unexpected guide fillet")
    axis = gp_Ax2(gp_Pnt(center[0], sign * start, center[2]), gp_Dir(0, sign, 0))
    torus = BRepPrimAPI_MakeTorus(axis, major, minor).Shape()
    return boolean(tube(center, sign, start, stop, major), torus, BOPAlgo_CUT)


def tools(center, sign, bands, distance):
    for k, (low, high, radius) in enumerate(bands):
        if k == 2:
            yield fillet_tool(center, sign, bands)
        yield tube(center, sign, low, high + distance, radius)


def verify_envelope(screw, center, sign, bands):
    # The union covers the actual solid, including the head and its recess.
    # Each band is rotation invariant about the common axis.
    components = tools(center, sign, bands, 0.)
    tool = next(components)
    for component in components:
        tool = boolean(tool, component, BOPAlgo_FUSE)
        if tool is None:
            raise ValueError("Empty screw envelope")
    if boolean(screw, tool, BOPAlgo_CUT) is not None:
        raise ValueError("Screw extends outside its rotation envelope")


def blockers(solids, boxes, screw, mate, center, sign, bands, distance):
    # mate=None is used for the derived geometry and checks every other solid.
    other = {i for i in solids if i not in (screw, mate)}
    blocked = set()
    for tool in tools(center, sign, bands, distance):
        swept = bounds(tool)
        for i in sorted(other - blocked):
            box = boxes[i]
            if any(swept[k] > box[k+3] or box[k] > swept[k+3] for k in range(3)):
                continue
            if boolean(solids[i], tool, BOPAlgo_COMMON) is not None:
                blocked.add(i)
    return sorted(blocked)


def candidate(i, name, family, solids, boxes, cylinders, audit):
    ids, prefix, mate, length, diameter, drill, pitch = family
    if i not in ids or not name.startswith(prefix) or (length and f"8x{length}." not in name):
        raise ValueError(f"Unexpected screw name for #{i}")
    thread = feature(cylinders[i], False, diameter / 2)
    center = thread.center
    head = feature(cylinders[i], False, 6.5, center)
    bore = feature(cylinders[mate], True, drill / 2, center)
    if min(thread.high, bore.high) <= max(thread.low, bore.low):
        raise ValueError(f"No cylindrical engagement for #{i}")
    sign = 1 if head.low > thread.low else -1
    tip, end = -end_plane(solids[i], -sign), end_plane(solids[i], sign)
    exit_plane = end_plane(solids[mate], sign)
    engagement = exit_plane - tip
    if length:
        shoulder = head.low if sign > 0 else -head.high
        if abs(shoulder - tip - length) > 1e-6:
            raise ValueError(f"Unexpected under-head length for #{i}")
        bands = [(tip, shoulder, 4.), (shoulder, end, 6.5)]
    else:
        # A reduced neck leads into a 9 mm smooth guide shank. The
        # under-head fillet connects the last two cylindrical bands.
        shank = feature(cylinders[i], False, 4.5, center)
        shoulder = shank.low if sign > 0 else -shank.high
        fillet = shank.high if sign > 0 else -shank.low
        head_start = head.low if sign > 0 else -head.high
        bands = [(tip, shoulder, 3.), (shoulder, fillet, 4.5), (head_start, end, 6.5)]
    if engagement <= 0 or exit_plane > shoulder + 1e-8:
        raise ValueError(f"Mate projects beyond the threaded end for #{i}")
    verify_envelope(solids[i], center, sign, bands)
    # Until the tip clears the exit plane, the only permitted overlap is
    # the thread cylinder. The rest of the envelope starts past the mate.
    permitted = tube(center, sign, tip, exit_plane, diameter / 2)
    common = boolean(solids[i], solids[mate], BOPAlgo_COMMON)
    if common is None or boolean(common, permitted, BOPAlgo_CUT) is not None:
        raise ValueError(f"Unexplained overlap between #{i} and #{mate}")
    record = audit[tuple(sorted((i, mate)))]
    if record["status"] != "overlap" or not math.isclose(
            volume(common)[0], record["volume_mm3"], rel_tol=1e-7):
        raise ValueError(f"Source audit differs for #{i} and #{mate}")
    # Move the trailing tip 1 mm beyond every stationary assembly part.
    distance = max(span(box, sign)[1] for j, box in boxes.items() if j != i) + 1. - tip
    if distance < engagement:
        raise ValueError(f"Insufficient removal distance for #{i}")
    stops = blockers(solids, boxes, i, mate, center, sign, bands, distance)
    return dict(id=i, mate=mate, name=name, axis=[0, sign, 0], center=center,
                pitch=pitch, engagement=engagement, turns=engagement / pitch,
                distance=distance, blockers=stops, diameter=diameter, bore=drill,
                thread_y=[thread.low, thread.high], hole_y=[bore.low, bore.high],
                overlap_y=[bounds(common)[1], bounds(common)[4]],
                volume_mm3=record["volume_mm3"], envelope=bands,
                fillet_radius=None if length else .6)


def derived_solids(solids, changes=None):
    """Return new plate solids by ID, preserving the input STEP and shapes.

    This is a hypothetical clearance model, not a repair to the source.
    Cut only the identified nominal shanks, plus the measured head fillet
    where the smooth 9 mm guide touches the upper plate.
    """
    result = {k: solids[k] for k in (4, 5)}
    holes = {k: list(y_cylinders(k, result[k])) for k in result}
    for ids, _, mate, length, diameter, drill, _ in FAMILIES:
        for i in ids:
            screw = list(y_cylinders(i, solids[i]))
            shaft = feature(screw, False, diameter / 2)
            c = shaft.center
            if length:
                # Stop at the installed tip. The bottom of the blind hole
                # stays intact. Its rim is the only other intersected zone.
                cutter = tube(c, 1, shaft.low, shaft.high, 4.)
            else:
                # The M6 end sweeps the 5 mm hole and its chamfer to
                # nominal diameter, including the reduced-neck region.
                y0, y1 = span(bounds(solids[mate]), 1)
                cutter = tube(c, 1, y0 - 1, y1 + 1, 3.)
            cuts = [(mate, drill / 2, diameter / 2, cutter, "nominal_thread")]
            if not length:
                feature(screw, False, 4.5, c)
                # Only the smooth shank and its round touch plate 5 here.
                # Subtracting the actual part limits removal to this overlap.
                cuts.append((5, 4., 4.5, solids[i], "guide_with_fillet"))
            for k, old, new, tool, kind in cuts:
                feature(holes[k], True, old, c)
                plate = result[k]
                modified = boolean(plate, tool, BOPAlgo_CUT)
                if modified is None:
                    raise ValueError(f"Lost plate #{k}")
                bodies = TopExp_Explorer(modified, TopAbs_SOLID)
                result[k] = TopoDS.Solid_s(bodies.Current())
                bodies.Next()
                if bodies.More():
                    raise ValueError(f"Split plate #{k}")
                if changes is not None:
                    removed = boolean(plate, tool, BOPAlgo_COMMON)
                    amount, error = volume(removed)
                    if not math.isfinite(amount) or amount <= 0 or error > 1e-5:
                        raise ValueError(f"Invalid relief volume in plate #{k}")
                    changes.append(dict(id=k, screw=i, kind=kind, original_radius=old,
                                        radius=new, volume_mm3=amount, bounds=bounds(removed)))
    return result


def relief_report(solids, threads, source):
    changes = []
    modified = derived_solids(solids, changes)
    amounts = {k: math.fsum(c["volume_mm3"] for c in changes if c["id"] == k) for k in modified}
    raw = {(p["a"], p["b"]): p["volume_mm3"] for p in source["pairs"]}
    for c in changes:
        # Plate 4 needs extra clearance for the tip sweeping past the neck.
        if c["id"] == 5 and not math.isclose(c["volume_mm3"], raw[5, c["screw"]], rel_tol=1e-7):
            raise ValueError("Cut outside the measured upper plate overlap")
    for i, total in amounts.items():
        delta = volume(solids[i])[0] - volume(modified[i])[0]
        if not math.isclose(delta, total, abs_tol=.001):
            raise ValueError(f"Volume check failed for plate #{i}")
    assembly = {**solids, **modified}
    boxes = {i: bounds(s) for i, s in assembly.items()}
    moves = []
    for row in threads:
        stops = blockers(assembly, boxes, row["id"], None, row["center"], row["axis"][1],
                         row["envelope"], row["distance"])
        if row["mate"] in stops or (row["id"] >= 23 and 5 in stops):
            raise ValueError(f"Relief did not clear screw #{row['id']}")
        moves.append({**row, "blockers": stops})
    return dict(model="hypothetical_relief", threads=moves, changes=changes,
                removed_mm3=amounts, checks_mate=True)


def diagnose():
    def read(folder):
        return json.loads((SAMPLE / folder / f"{CODE}.json").read_text(encoding="utf-8"))

    parts, source = read("parts"), read("audit")
    path = SAMPLE / "step" / f"{CODE}.step"
    if (source["id"] != CODE or source["sha256"] != sha256(path.read_bytes()).hexdigest()
            or source["invalid_parts"] or len(parts) != source["part_count"]):
        raise ValueError("Invalid source audit")
    solids, boxes = {}, {}
    for i, ((info, solid), part) in enumerate(zip(leaves(path), parts, strict=True), 1):
        if i != part["id"] or info["occurrence"] != part["occurrence"]:
            raise ValueError(f"Part mismatch at #{i}")
        solids[i] = solid
        boxes[i] = bounds(solid)
    cylinders = {i: list(y_cylinders(i, solids[i])) for i in (4, 5, *range(12, 19), *range(23, 27))}
    audit = {(p["a"], p["b"]): p for p in source["pairs"] if p["status"] != "clear"}
    threads = [candidate(i, parts[i-1]["name"], family, solids, boxes, cylinders, audit)
               for family in FAMILIES for i in family[0]]
    unresolved = []
    for row in threads:
        i = row["id"]
        del audit[tuple(sorted((i, row["mate"])))]
        if (5, i) in audit:
            # This is bulk penetration of a smooth guide, a distinct pair
            # from the possible M6 thread at the other end of the screw.
            shank = feature(cylinders[i], False, 4.5, row["center"])
            hole = feature(cylinders[5], True, 4., row["center"])
            if 5 not in row["blockers"]:
                raise ValueError(f"Missing guide interference for #{i}")
            unresolved.append(dict(**audit.pop((5, i)), reason="smooth_shank_interference",
                                   shank_radius=shank.radius, bore_radius=hole.radius,
                                   shank_y=[shank.low, shank.high], hole_y=[hole.low, hole.high]))
    unresolved.extend(audit.values())
    return dict(id=CODE, sha256=source["sha256"], threads=threads, unresolved=unresolved,
                derived=relief_report(solids, threads, source),
                assumptions="Right-hand, single-start M8x1.25 and M6x1.0. STEP has no thread faces.",
                convention="mm. Positive turns about axis. Screw to engagement then translate "
                           "to total distance. Envelope bands are [min dot axis, max dot axis, radius]. "
                           "The quarter-round between bands 2 and 3 is checked separately. "
                           "Original blockers exclude the mate. Derived blockers include it. "
                           "Per-thread hole and overlap measurements describe the original STEP.")


if __name__ == "__main__":
    report = diagnose()
    output = SAMPLE / "threads" / f"{CODE}.json"
    output.parent.mkdir(exist_ok=True)
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output)
    for row in report["threads"]:
        print(row["id"], row["mate"], row["engagement"], row["distance"], row["blockers"])
