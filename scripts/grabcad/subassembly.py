"""Plan secondary operations at an isolated station after a group exits.

All poses in this file are local to that station, in installed coordinates.
The parent transfer is never counted twice. Optional interference-relief
copies use separate files, counts and labels. The original STEP is read-only.
"""
import argparse
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
import struct
import subprocess
import tempfile

import numpy as np
from OCP.BOPAlgo import BOPAlgo_CUT
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

from check_path import translated
from export_meshes import leaves, write_part
from fit import boolean, cylinder
from interference import bounds, common, volume
from plan_batch import BIN, SAMPLE, read, save, make_graphs, solve
from run import xyz

CASES = ("07", "08", "10", "14", "16", "17", "18", "20")
OUTPUT = SAMPLE / "subassembly"
CLI = BIN.parent / "ansatz-cli"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def mul(axis, distance):
    return [v * distance for v in axis]


def sweep(path, vectors, mode=""):
    command = [BIN / "sweep_edges", path]
    if mode:
        command.append(mode)
    return json.loads(subprocess.check_output(command, input=json.dumps(vectors).encode()))


def mesh_data(solids, precision):
    """OCCT returns duplicate trim points differing in the last few bits.

    Weld at 1e-9 mm and require paired, oppositely oriented edges before
    using the normals for the no-new-entry test.
    """
    result = {}
    for i, solid in solids.items():
        stream = BytesIO()
        _, _, missing = write_part(BytesIO(), i, BRepBuilderAPI_Copy(solid).Shape(), precision, stream)
        require(not missing, f"#{i}: missing faces")
        stream.seek(0)
        _, n, k = struct.unpack("<III", stream.read(12))
        v = np.frombuffer(stream.read(24*n), "<f8").reshape(-1, 3).round(9)
        f = np.frombuffer(stream.read(4*k), "<u4").reshape(-1, 3)
        v, inv = np.unique(v, axis=0, return_inverse=True)
        f = inv.ravel()[f].astype("<u4")
        f = f[~(f == np.roll(f, 1, axis=1)).any(axis=1)]
        edges = np.column_stack([f.ravel(), np.roll(f, -1, axis=1).ravel()])
        unique, count = np.unique(edges, axis=0, return_counts=True)
        require(len(f) and (count == 1).all() and
                np.array_equal(unique, np.unique(edges[:, ::-1], axis=0)),
                f"#{i}: inconsistent mesh orientation or open shell")
        a, b, c = (v[f[:, k]] - v[0] for k in range(3))
        require(np.sum(a * np.cross(b, c)) > 0, f"#{i}: inverted mesh")
        result[i] = v, f
    return result


def blockers_at(data, moving, shift, delta, mode):
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "pair.bin"
        with path.open("wb") as f:
            for i, (vertices, triangles) in data.items():
                v = vertices + shift if i == moving else vertices
                f.write(struct.pack("<III", i, len(v), triangles.size))
                f.write(v.astype("<f8").tobytes())
                f.write(triangles.tobytes())
        return [j for i, j in sweep(path, [delta], mode)[0] if i == moving]


def one_solid(shape):
    require(shape is not None, "Empty cut")
    solids = TopExp_Explorer(shape, TopAbs_SOLID)
    require(solids.More(), "No solid after relief")
    solid = solids.Current()
    solids.Next()
    require(not solids.More(), "Relief splits the part")
    return solid


def check_pair_motion(a, b, offset, delta):
    frames = []
    for t in (0., .001, .01, .05, .25, .5, .75, 1.):
        pos = offset + t * np.array(delta)
        result = common(translated(a, pos, 1.), b)
        require(result["status"] == "clear", f"Unresolved station pose {pos}: {result}")
        frames.append(dict(t=t, **result))
    return frames


def departure(data, moving, u, v):
    """Test both signs on all principal axes against the original material.

    The direction may remove existing interference but must never cause
    new material entry in either body's local frame.
    """
    trials = []
    for k in range(3):
        for sign in (-1., 1.):
            axis = [0., 0., 0.]
            axis[k] = sign
            length = (u[k+3] - v[k] if sign < 0 else v[k+3] - u[k]) + .5
            hits = blockers_at(data, moving, np.zeros(3), axis, "entry")
            trials.append(dict(axis=axis, distance=length, blockers=hits))
    clear = [q for q in trials if not q["blockers"]]
    require(clear, "No direction without additional intrusion")
    return min(clear, key=lambda q: q["distance"]), trials


def turn_distance(data, i, a, b, axis, limit, axial):
    """Choose the first sampled corner with clearance against uncut stock.

    Do not assume monotonic feasibility. Probe in increasing 0.25 mm
    increments and require another 0.1 mm of lateral travel to pass too.
    The complete route is independently checked on the display variant.
    """
    def clear(distance):
        shift = np.array(axis) * distance
        return (not blockers_at(data, i, shift, axial, "segment")
                and common(translated(a, shift, 1.), b)["status"] == "clear")

    for k in range(1, math.ceil(limit / .25)):
        distance = .25 * k
        if distance + .1 < limit and clear(distance) and clear(distance + .1):
            return distance + .1
    require(clear(limit), "No safe turn")
    return limit


def relief_pair(code, group, solids, audit, changes):
    # Cut only the originally shared volume out of the stationary part.
    # The first leg must retreat without new material entry on BOTH sides.
    if code == "17":
        i, j = 3, 4
    elif code == "18":
        i, j = 8, 4
    else:
        i, j = max(group), min(group)
    require(set(group) == {i, j}, "Expected detached pair")
    pair = next(p for p in audit["pairs"] if {p["a"], p["b"]} == {i, j})
    require(pair["status"] == "overlap", "No confirmed volume to relieve")
    original = {p: solids[p] for p in (i, j)}
    a, b = original[i], original[j]
    raw = mesh_data(original, .004)
    direction, trials = departure(raw, i, bounds(a), bounds(b))
    n = direction["axis"]
    fixed = one_solid(boolean(b, a, BOPAlgo_CUT))
    lost = volume(b)[0] - volume(fixed)[0]
    require(lost > 0 and math.isclose(lost, pair["volume_mm3"], abs_tol=2e-5, rel_tol=1e-4),
            f"#{j}: volume mismatch {lost} vs {pair}")
    changes[j] = fixed
    u, v = bounds(a), bounds(fixed)
    distance = direction["distance"]
    comparison = {}
    # Pins leave below the workpiece. Keep the first leg lateral until
    # the entire axial sweep clears even the uncut wall.
    if code in ("18", "20") and n[2] == 0.:
        axial = [0., 0., -(u[5] - v[2] + 1.)]
        distance = turn_distance(raw, i, a, b, n, distance, axial)
        legs = [mul(n, distance), axial]
        reference = [0., 0., -1.]
        comparison = dict(offset=reference, original=common(translated(a, reference, 1.), b),
                          relieved=common(translated(a, reference, 1.), fixed))
    else:
        legs = [mul(n, distance)]
    data = mesh_data({i: a, j: fixed}, .004)
    shift = np.zeros(3)
    checks = []
    for number, delta in enumerate(legs):
        blocked = blockers_at(data, i, shift, delta, "segment")
        method = "finite_mesh"
        if blocked and code == "18" and number == 0 and n == [0., -1., 0.]:
            # Exact circular pin: for y >= centre the -Y sweep is a subset
            # of the initial cylinder, already cut away. Below its centre
            # an enclosing prism has to be empty over the whole departure.
            y = (u[1] + u[4]) / 2
            box = BRepPrimAPI_MakeBox(gp_Pnt(u[0], v[1]-1., u[2]), gp_Pnt(u[3], y, u[5])).Shape()
            require(common(b, box)["status"] == "clear", "Pin catches on lower wall")
            pin = translated(cylinder(2.5, -3., 10.), [(u[0]+u[3])/2, y, 0.], 1.)
            require(boolean(a, pin, BOPAlgo_CUT) is None and boolean(pin, a, BOPAlgo_CUT) is None,
                    "Unexpected pin geometry")
            method = "cylinder_half_space"
        else:
            require(not blocked, f"{code} #{i} hits {blocked}")
        if code == "18" and number == 1:
            # Also test the union of all pin poses on the second leg
            # against the unmodified wall, independently of tessellation.
            origin = [(u[0]+u[3])/2, (u[1]+u[4])/2 + shift[1], 0.]
            envelope = translated(cylinder(2.5, -3. + delta[2], 10.), origin, 1.)
            require(common(b, envelope)["status"] == "clear", "Axial pin envelope blocked")
            method = "finite_mesh_and_cylinder"
        checks.append(dict(method=method, offset=delta, start=shift.tolist(),
                           frames=check_pair_motion(a, fixed, shift, delta)))
        shift += delta
    require(any(u[k+3] + shift[k] < v[k] or u[k] + shift[k] > v[k+3] for k in range(3)),
            "No separation at the endpoint")
    return dict(ids=[i], action="withdraw", offsets=legs, checks=checks,
                departure_trials=trials, direct_axial_probe=comparison,
                relief=dict(part=j, cutter=i, volume_mm3=lost, initial_mm3=pair["volume_mm3"],
                            no_new_entry=True))


def variant_mesh(code, solids, changes):
    """Build a display copy without changing the source or its mesh."""
    data = BytesIO()
    for i, solid in solids.items():
        mesh = changes.get(i, solid)
        _, _, missing = write_part(data, i, BRepBuilderAPI_Copy(mesh).Shape(),
                                    .004 if code != "16" else .018, BytesIO())
        require(not missing, f"{code}: missing faces after relief")
    (OUTPUT / f"{code}.bin").write_bytes(data.getvalue())
    return sha256(data.getvalue()).hexdigest()


def helical_drive(axis, center, lead, engagement, distance):
    """Use the native joint tracker, then release and translate.

    The rigid body's origin lies on the screw axis. Retain unwrapped
    phases for display and verify the measured motion independently.
    """
    require(len(axis) == len(center) == 3 and all(map(math.isfinite, [*center, *axis]))
            and abs(math.hypot(*axis) - 1.) < 1e-10, "Invalid screw axis")
    require(math.isfinite(lead) and lead != 0 and 0 < engagement <= distance < math.inf,
            "Invalid signed lead, engagement or travel")
    def rigid(i, p):
        pose = dict(translation=xyz(*p), rotation=dict(vector=[0., 0., 0.]))
        return dict(id=i, geometry=dict(type="rigid3", pose=pose))

    def line(p):
        return dict(origin=xyz(*p), direction=xyz(*axis))

    zero = [0., 0., 0.]
    joint = dict(type="helical", a=1, b=2, a_axis=line(center), b_axis=line(zero), lead=lead)
    model = dict(entities=[rigid(1, zero), rigid(2, center)],
                 constraints=[dict(id=1, kind=dict(type="fixed", a=1)), dict(id=2, kind=joint)])
    duration = max(800, round(450 * abs(engagement / lead)))
    steps = [dict(action="drive", joint_id=2, coordinate="slide", target=engagement, duration_ms=duration),
             dict(action="release", constraints=[2])]
    if distance > engagement:
        steps.append(dict(action="translate", id=2, duration_ms=950,
                          offset=mul(axis, distance - engagement)))
    request = dict(model=model, steps=steps, limits=[dict(joint_id=2, coordinate="slide",
                                                        min=0., max=engagement)])
    report = json.loads(subprocess.check_output([CLI, "sequence"], input=json.dumps(request).encode()))
    require(report["complete"], "Joint motion blocked")
    drive = report["segments"][0]
    require(drive["max_residual"] <= 1e-6, "Excessive screw residual")
    last = 0.
    samples = []
    n = np.array(axis)
    for frame in drive["frames"]:
        pose, = frame["poses"]
        rot = np.array(pose["rotation"])
        pos = np.array(pose["translation"]) - center
        angle = float(rot @ n)
        last += math.remainder(angle - last, math.tau)
        slide = float(pos @ n)
        require(np.linalg.norm(pos - slide*n) < 1e-6 and np.linalg.norm(rot - angle*n) < 1e-6
                and abs(last * lead / math.tau - slide) < 1e-6
                and abs(engagement * frame["t"] - slide) < 1e-6, "Helix drift")
        samples.append([frame["t"], slide, last / math.tau])
    final = report["segments"][-1] if len(steps) == 3 else drive
    endpoint = np.array(final["frames"][-1]["poses"][0]["translation"])
    require(np.linalg.norm(endpoint - center - n * distance) < 1e-6
            and abs(last / math.tau - engagement / lead) < 1e-6, "Incorrect screw endpoint")
    return dict(axis=axis, center=center, engagement=engagement, lead=lead, assumed=True,
                turns=last / math.tau, residual=drive["max_residual"], samples=samples,
                duration_ms=duration, distance=distance)


def restricted_plan(code, ids, fixed, joints, guides):
    """Re-solve only the detached subgraph, retaining all unrelated locks.

    Joint-specific swept envelopes replace outgoing rows only at the
    certified orientation. Nothing can move the fastener on another axis.
    """
    parts = [dict(id=p["id"], min=p["min"], max=p["max"], fixed=p["id"] == fixed)
             for p in read("parts", code) if p["id"] in ids]
    # Reapply explicit vetoes *after* geometric replacements. A proven
    # fit may clear a mesh blocker but cannot remove an external veto.
    vetoes = read("plans", code)["vetoes"]
    graphs = make_graphs(read("axes", code), read("edges", code), read("audit", code),
                         read("fit", code), vetoes, parts=read("parts", code), witnesses=read("witness", code))
    for index, graph in enumerate(graphs):
        edges = {(i, j) for i, j in graph["edges"] if i in ids and j in ids}
        for i, joint in joints.items():
            edges = {(a, b) for a, b in edges if a != i}
            if math.dist(graph["axis"], joint["axis"]) < 1e-10:
                edges.update((i, j) for j in joint["blockers"] if j in ids)
            else:
                edges.add((i, fixed))
        for i, guide in guides.items():
            if math.dist(graph["axis"], guide["axis"]) < 1e-10:
                edges.discard((i, guide["mate"]))
            else:
                edges.add((i, fixed))
        edges.update((j, i) if index % 2 else (i, j) for d, i, j in vetoes
                     if d == index // 2 and i in ids and j in ids)
        graph["edges"] = sorted(edges)
    return solve(parts, graphs, 1)["steps"]


def threaded_group(code, ids, solids, evidence, derived):
    guides, joints, nuts = {}, {}, {}
    if code == "16":
        bushings = read("threads", "bushings")
        require(bushings["sha256"] == evidence["sha256"], "Stale bushing data")
        guides = {s["ids"][0]: s for s in bushings["steps"]}
    if derived:
        require(evidence["derived"]["checks_mate"], "Unchecked screw bore")
        joints = {s["id"]: s for s in evidence["derived"]["threads"]}
        nuts = {s["id"]: s for s in evidence["derived"].get("nut_moves", [])}
    plan = restricted_plan(code, ids, 5 if code == "16" else 2, {**joints, **nuts}, guides)
    remaining = set(ids)
    result = []
    for step in plan:
        i, = step["ids"]
        remaining.remove(i)
        if i in joints:
            joint = joints[i]
            require(not remaining.intersection(joint["blockers"]), "Screw path obstructed")
            drive = helical_drive(joint["axis"], joint["center"], joint["pitch"],
                                   joint["engagement"], joint["distance"])
            result.append(dict(ids=[i], action="unscrew", drive=drive, mate=joint["mate"],
                               offsets=[mul(joint["axis"], joint["distance"])]))
            continue
        if i in nuts:
            nut = nuts[i]
            require(not remaining.intersection(nut["blockers"]), "Nut path obstructed")
            offset = mul(nut["axis"], nut["distance"])
            method = "nut"
        elif i in guides:
            guide = guides[i]
            offset = guide["offset"]
            method = "stepped_guide"
        else:
            offset = step["offset"]
            method = "straight"
        checks = []
        for j in sorted(remaining):
            u, v = bounds(solids[i]), bounds(solids[j])
            if any(u[k+3] + max(0., offset[k]) < v[k] or u[k] + min(0., offset[k]) > v[k+3]
                   for k in range(3)):
                continue
            if i in guides:
                require(j in guides[i]["checked_against"], "Guide sweep exceeds verified scope")
            checks.append(dict(other=j, frames=check_pair_motion(solids[i], solids[j],
                                                                 np.zeros(3), offset)))
        result.append(dict(ids=[i], action=method, offsets=[offset], checks=checks))
    return result


def tasks(code, parent, evidence, solids, changes, derived):
    ids = parent["ids"]
    if code in ("14", "16"):
        return threaded_group(code, ids, {**solids, **changes}, evidence, derived)
    if code in ("17", "18", "20"):
        return [relief_pair(code, ids, solids, read("audit", code), changes)] if derived else []
    if code == "08":
        row, = [s for s in evidence["steps"] if s["ids"][0] in ids]
        require(set(row["group"]) == set(ids), "Stale exhaust group")
        return [dict(ids=row["ids"], action="fitting", offsets=[row["offset"]])]
    if code == "10":
        test = evidence["demo"]
        require(test["verified"] and test["detached_only"] and set(ids) == {3, 4, 11}, "Unverified clamp")
        distance = math.hypot(*test["offset"])
        drive = helical_drive(evidence["axis"], evidence["origin"], test["example_lead_mm_per_turn"],
                              distance, distance)
        return [dict(ids=test["ids"], action="adjust", drive=drive, offsets=[test["offset"]],
                     remove=False)]
    require(code == "07" and ids == evidence["after"]
            and parent["offset"] == evidence["extraction_offset"], "Unexpected bearing group")
    joints = {s["ids"][0]: dict(s, blockers=[]) for s in evidence["steps"]}
    rows = restricted_plan(code, ids, 2, joints, {})
    result = []
    for row in rows:
        i, = row["ids"]
        s = joints[i]
        require(s["rotation"] == "any" and s["diameter_mm"] == 2., "Unexpected set screw")
        drive = helical_drive(s["axis"], s["center"], .4, s["release_mm"], s["distance"])
        result.append(dict(ids=[i], action="unscrew", drive=drive, mate=2, offsets=[s["offset"]]))
    return result


def refine(code):
    path = SAMPLE / "step" / f"{code}.step"
    plan = read("plans", code)
    evidence = read("threads", code) if code in ("07", "08", "10", "14", "16") else {}
    require(digest(path) == plan["sha256"] == evidence.get("sha256", plan["sha256"]),
            "Input STEP changed")
    solids = {i: s for i, (_, s) in enumerate(leaves(path), 1)}
    changes = {}
    report = dict(id=code, sha256=plan["sha256"],
                  parent_sha256=digest(SAMPLE / "plans" / f"{code}.json"))
    if evidence:
        report["evidence_sha256"] = digest(SAMPLE / "threads" / f"{code}.json")
    if code == "16":
        report["guide_sha256"] = digest(SAMPLE / "threads/bushings.json")
    for derived in ([False, True] if code in ("14", "16", "17", "18", "20") else [False]):
        if derived and code in ("14", "16"):
            if code == "14":
                from knobs import derived_solids
            else:
                from die_threads import derived_solids
            changes.update(derived_solids(solids))
        groups = []
        for index, parent in enumerate(plan["steps"]):
            ids = parent["ids"]
            if len(ids) < 2:
                continue
            remaining = set(ids)
            steps = tasks(code, parent, evidence, solids, changes, derived)
            for s in steps:
                require(set(s["ids"]) < remaining, f"Invalid secondary removal {s['ids']}")
                s["active"] = sorted(remaining)
                if s.get("remove", True):
                    remaining.difference_update(s["ids"])
            groups.append(dict(parent=index, members=ids, steps=steps, remaining=sorted(remaining)))
        unresolved = sum(len(g["remaining"]) for g in groups if len(g["remaining"]) > 1)
        resolved = sum(len(g["members"]) for g in groups) - unresolved
        result = dict(groups=groups, resolved=resolved, unresolved=unresolved,
                      operations=sum(len(g["steps"]) for g in groups))
        if derived:
            result["mesh_sha256"] = variant_mesh(code, solids, changes)
            result["modified_ids"] = sorted(changes)
        report["relieved" if derived else "original"] = result
        print(code, "relieved" if derived else "original", resolved, unresolved,
              [[s["ids"][0] for s in g["steps"]] for g in groups], flush=True)
    save("subassembly", code, report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ids", nargs="*", help="two-digit model numbers")
    args = parser.parse_args()
    OUTPUT.mkdir(exist_ok=True)
    for case in args.ids or CASES:
        refine(case)
