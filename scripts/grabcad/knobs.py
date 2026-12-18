"""Sample 14 detached mirror mount. Preserve the STEP and its audit.

Hold the locknut while backing the R3.5 knob out along -Y. The assigned
right-hand single-start M7 x 1 lead is hypothetical. A sleeve expansion
is a separate geometric experiment limited to existing intersections.
"""

import json
import math
from hashlib import sha256

from OCP.BOPAlgo import BOPAlgo_COMMON, BOPAlgo_CUT, BOPAlgo_FUSE
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from die_threads import tube, y_cylinders
from export_meshes import SAMPLE, leaves
from fit import boolean
from interference import bounds, volume


KNOBS = (4, 6, 8)
MOUNT = 2
PITCH = 1.
AXIS = [0, -1, 0]


def cylinder(solid, i, radius, inner=False, center=None):
    # The STEP author split each cylindrical face into two patches.
    found = [c for c in y_cylinders(i, solid) if c.inner == inner
             and abs(c.radius - radius) < 1e-7
             and (center is None or math.dist(c.center, center) < 1e-7)]
    if len(found) != 2 or math.dist(found[0].center, found[1].center) > 1e-7 or any(
            abs(getattr(found[0], k) - getattr(found[1], k)) > 1e-7 for k in ("low", "high")):
        raise ValueError(f"Unconfirmed R{radius} cylinder on #{i}")
    return found[0]


def derived_solids(solids, changes=None):
    """Return only a copy of the mount with the three shaft seats relieved."""
    plate = solids[MOUNT]
    for i in KNOBS:
        shaft = cylinder(solids[i], i, 3.5)
        hole = cylinder(plate, MOUNT, 2.5, True, shaft.center)
        lo, hi = max(shaft.low, hole.low), min(shaft.high, hole.high)
        if hi <= lo or abs(lo - hole.low) > 1e-7:
            raise ValueError(f"Unconfirmed shoulder for knob #{i}")
        # Stop at the 3.5 -> 2.2 mm shoulder. The narrower bore section
        # near the ball end is outside the swept shaft and stays intact.
        cutter = tube(shaft.center, 1, lo, hi, 3.5)
        cut = boolean(plate, cutter, BOPAlgo_CUT)
        if cut is None:
            raise ValueError("Missing mount")
        bodies = TopExp_Explorer(cut, TopAbs_SOLID)
        modified = TopoDS.Solid_s(bodies.Current())
        bodies.Next()
        if bodies.More():
            raise ValueError("Unexpected split of the mount")
        if changes is not None:
            removed = boolean(plate, cutter, BOPAlgo_COMMON)
            amount, error = volume(removed)
            if (not math.isfinite(error) or error > 1e-5 or
                    not math.isclose(amount, math.pi * (3.5**2 - 2.5**2) * (hi-lo), rel_tol=1e-7)):
                raise ValueError("Cut differs from the overlap annulus")
            changes.append(dict(id=MOUNT, screw=i, kind="shaft_relief", original_radius=2.5,
                                radius=3.5, volume_mm3=amount, bounds=bounds(removed)))
        plate = modified
    return {MOUNT: plate}


def swept(solids, i, center, bands):
    # Each cylindrical band is invariant under arbitrary spin. Prove
    # containment before testing its extended axial sweep against all
    # other parts, including the locknut and the support plate.
    shape = tube(center, -1, *bands[0])
    for band in bands[1:]:
        shape = boolean(shape, tube(center, -1, *band), BOPAlgo_FUSE)
    if boolean(solids[i], shape, BOPAlgo_CUT) is not None:
        raise ValueError(f"Insufficient envelope for #{i}")
    distance = max(-bounds(s)[1] for j, s in solids.items() if i != j) + 1. - bands[0][0]
    blocked = set()
    for lo, hi, radius in bands:
        tool = tube(center, -1, lo, hi + distance, radius)
        for j, body in solids.items():
            if j != i and j not in blocked and boolean(body, tool, BOPAlgo_COMMON) is not None:
                blocked.add(j)
    return dict(id=i, axis=AXIS, center=center, distance=distance,
                envelope=bands, blockers=sorted(blocked))


def pair(solids, i):
    knob, nut = solids[i], solids[i+1]
    shaft = cylinder(knob, i, 3.5)
    center = shaft.center
    neck = cylinder(knob, i, 2.2, center=center)
    head = cylinder(knob, i, 5., center=center)
    thread = cylinder(nut, i+1, 3.5, True, center)
    rim = cylinder(nut, i+1, 6., center=center)
    if not head.high < thread.low < thread.high < shaft.high:
        raise ValueError(f"Unexpected locknut position for #{i}")
    # The hemispherical tip touches its circumscribed cylinder. Pad
    # only that band outwards 0.01 mm to avoid a tangent boolean.
    bands = [(-neck.high - 2.21, -shaft.high, 2.21),
             (-shaft.high, -head.high, 3.5), (-head.high, -head.low, 5.)]
    move = swept(solids, i, center, bands)
    engagement = shaft.high - thread.low
    move.update(mate=i+1, pitch=PITCH, engagement=engagement, turns=engagement/PITCH,
                diameter=7., bore=7., thread_y=[shaft.low, shaft.high],
                hole_y=[thread.low, thread.high])
    nut_move = swept(solids, i+1, center, [(-rim.high, -rim.low, 6.)])
    return move, nut_move


def diagnose():
    audit = json.loads((SAMPLE / "audit/14.json").read_text(encoding="utf-8"))
    labels = json.loads((SAMPLE / "parts/14.json").read_text(encoding="utf-8"))
    step = SAMPLE / "step/14.step"
    digest = sha256(step.read_bytes()).hexdigest()
    if audit["sha256"] != digest or audit["invalid_parts"]:
        raise ValueError("Invalid source audit")
    solids = {}
    for i, ((info, solid), part) in enumerate(zip(leaves(step), labels, strict=True), 1):
        if part["id"] != i or info["occurrence"] != part["occurrence"]:
            raise ValueError(f"Source mismatch at #{i}")
        solids[i] = solid
    for i in KNOBS:
        if labels[i-1]["name"] != "Knurled knob" or labels[i]["name"] != "Locknut":
            raise ValueError(f"Unexpected part names for #{i}")
    raw = {(p["a"], p["b"]): p for p in audit["pairs"] if p["status"] != "clear"}
    changes = []
    modified = {**solids, **derived_solids(solids, changes)}
    original, nuts = zip(*(pair(solids, i) for i in KNOBS))
    moves, after = zip(*(pair(modified, i) for i in KNOBS))
    for change, before, move, nut in zip(changes, original, moves, after, strict=True):
        i = change["screw"]
        record = raw.pop((MOUNT, i))
        if record["status"] != "overlap" or not math.isclose(
                record["volume_mm3"], change["volume_mm3"], rel_tol=1e-7):
            raise ValueError("Relief extends beyond original interference")
        if before["blockers"] != [MOUNT] or move["blockers"] or nut["blockers"] != [i]:
            raise ValueError(f"Unconfirmed removal order for #{i}")
    total = math.fsum(c["volume_mm3"] for c in changes)
    if not math.isclose(volume(solids[MOUNT])[0] - volume(modified[MOUNT])[0], total, abs_tol=1e-4):
        raise ValueError("Inconsistent relieved volume")
    return dict(id="14", sha256=digest, threads=original, nut_moves=nuts,
                assumptions="M7x1 right-handed, single-start, unmeasured. Hold the nut while "
                            "turning the knob. Translate the nut after the knob leaves.",
                convention="mm. Positive turns about axis. Total distance includes engagement. "
                           "Envelope bands are [min dot axis, max dot axis, radius].",
                unresolved=list(raw.values()),
                derived=dict(model="hypothetical_relief", threads=moves, nut_moves=after,
                             changes=changes, removed_mm3={MOUNT: total}, checks_mate=True))


if __name__ == "__main__":
    report = diagnose()
    path = SAMPLE / "threads/14.json"
    path.parent.mkdir(exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)
    print(path, report["derived"]["removed_mm3"])
