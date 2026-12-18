"""Build direction graphs and run the Rust single and rigid-group planners."""
import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SAMPLE = ROOT / "local-data/grabcad/sample20"
BIN = ROOT / "target/release/examples"


def read(folder, code):
    return json.loads((SAMPLE / folder / f"{code}.json").read_text(encoding="utf-8"))


def save(folder, code, data):
    path = SAMPLE / folder / f"{code}.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def open_shells(path):
    """Check edge incidence after welding identical vertex coordinates."""
    defects = {}
    with path.open("rb") as stream:
        while header := stream.read(12):
            i, n, k = struct.unpack("<III", header)
            points = np.fromfile(stream, dtype="<f8", count=3*n).reshape(-1, 3)
            faces = np.fromfile(stream, dtype="<u4", count=k).reshape(-1, 3)
            inv = np.unique(points, return_inverse=True, axis=0)[1].ravel()
            tris = inv[faces]
            tris = tris[~(tris == np.roll(tris, -1, axis=1)).any(axis=1)]
            edges = np.column_stack((tris.ravel(), np.roll(tris, -1, axis=1).ravel()))
            _, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
            bad = int(np.count_nonzero(counts != 2))
            if bad or not len(counts):
                defects[i] = bad
    return defects


def box_sweep(a, b, axis):
    lo, hi = 0., float("inf")
    for k, v in enumerate(axis):
        low = b["min"][k] - a["max"][k]
        high = b["max"][k] - a["min"][k]
        if not v:
            if low > 0 or high < 0:
                return False
        else:
            start, end = sorted((low / v, high / v))
            lo, hi = max(lo, start), min(hi, end)
    return lo <= hi


def extra_obstacles(code, parts, axes, edges, defects):
    """Backstop open shells using continuous bounds of the STEP bodies.

    First test the exact translation interval of the world boxes. For
    remaining candidates align the CAD model to the sweep and re-bound
    its surfaces there. A transverse gap cannot close during translation.
    """
    from OCP.TopLoc import TopLoc_Location
    from OCP.gp import gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf
    from export_meshes import leaves
    from interference import bounds

    solids = {i: body for i, (_, body) in enumerate(leaves(SAMPLE / "step" / f"{code}.step"), 1)}
    for axis, pairs in zip(axes, edges, strict=True):
        trsf = gp_Trsf()
        trsf.SetTransformation(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(*axis)))
        location = TopLoc_Location(trsf)
        aligned = {}
        for a in parts:
            for b in parts:
                i, j = a["id"], b["id"]
                if i == j or (i not in defects and j not in defects):
                    continue
                if [i, j] in pairs or not box_sweep(a, b, axis):
                    continue
                for part in (i, j):
                    if part not in aligned:
                        aligned[part] = bounds(solids[part].Moved(location))
                x, y = aligned[i], aligned[j]
                if (x[2] > y[5] + 1e-6 or any(max(x[k], y[k]) > min(x[k+3], y[k+3]) + 1e-6
                                              for k in range(2))):
                    continue
                pairs.append([i, j])
        pairs.sort()


def sweep(code, meshes):
    axes = [entry["axis"] for entry in read("axes", code)]
    path64 = SAMPLE / "meshes64" / f"{code}.bin"
    raw = subprocess.check_output([BIN / "sweep_edges", path64],
                                  input=json.dumps(axes).encode())
    edges = json.loads(raw)
    path = meshes / f"{code}.bin"
    defects = open_shells(path64)
    parts = read("parts", code)
    if defects:
        extra_obstacles(code, parts, axes, edges, defects)
    save("edges", code, edges)
    save("geometry", code, dict(mesh_sha256=sha256(path.read_bytes()).hexdigest(),
                                planning_sha256=sha256(path64.read_bytes()).hexdigest(),
                                axes=axes, open_shells=defects))


def separate_boxes(a, b, axis):
    """Return true only for a separating support plane that cannot close.

    Allow 1e-10 mm for rounded coordinates on nominally coplanar STEP
    faces. Use this only after an empty common, never a positive volume.
    """
    for k, value in enumerate(axis):
        if value > 0 and a["min"][k] >= b["max"][k] - 1e-10:
            return True
        if value < 0 and a["max"][k] <= b["min"][k] + 1e-10:
            return True
    return False


def make_graphs(axes, edges, audit, fits, vetoes, parts, witnesses):
    # Preserve unresolved pairs and all initial intersections as rigid
    # connections. Only a separate geometric test may resolve an empty
    # common with a kernel warning, and then only for that direction.
    bodies = {p["id"]: p for p in parts}
    hard = {(p["a"], p["b"]) for p in witnesses}
    suspect = set()
    for p in audit["pairs"]:
        pair = (p["a"], p["b"])
        if p["status"] == "uncertain" and p["volume_mm3"] == 0:
            suspect.add(pair)
        elif p["status"] != "clear":
            hard.add(pair)
    hard |= {(b, a) for a, b in hard}
    suspect |= {(b, a) for a, b in suspect}
    exceptions = defaultdict(set)
    for fit in fits:
        k, a, b = fit["direction"], fit["a"], fit["b"]
        if k < 0 or [a, b] not in edges[k]:
            raise ValueError(f"Invalid cylindrical clearance for axis {k}, pair {a}, {b}")
        if (a, b) not in hard:
            exceptions[k].add((a, b))
    graphs = []
    for k, (row, pairs) in enumerate(zip(axes, edges, strict=True)):
        locked = {(i, j) for i, j in suspect
                  if not separate_boxes(bodies[i], bodies[j], row["axis"])}
        forward = ((set(map(tuple, pairs)) | locked) - exceptions[k]) | hard
        forward.update((a, b) for d, a, b in vetoes if d == k)
        for sign in (1, -1):
            graph = forward if sign == 1 else {(b, a) for a, b in forward}
            graphs.append(dict(axis=[sign * x for x in row["axis"]], edges=sorted(graph)))
    return graphs


def solve(parts, directions, limit):
    request = dict(parts=parts, directions=directions, clearance=1.0, max_group_size=limit)
    proc = subprocess.run([BIN / "group_plan"], input=json.dumps(request).encode(),
                          stdout=subprocess.PIPE, check=False)
    if proc.returncode not in (0, 1):
        raise RuntimeError("Invalid group planner input")
    return json.loads(proc.stdout)


def plan(code, meshes, use_fit, vetoes, witnesses):
    parts = read("inputs", code + ".aabb.plan")["parts"]
    axes, audit, edges = (read(folder, code) for folder in ("axes", "audit", "edges"))
    digest = sha256((SAMPLE / "step" / f"{code}.step").read_bytes()).hexdigest()
    if digest != audit["sha256"] or audit["invalid_parts"] or len(parts) != audit["part_count"]:
        raise ValueError(f"{code}: geometry audit not valid")
    geometry = read("geometry", code)
    if (geometry["mesh_sha256"] != sha256((meshes / f"{code}.bin").read_bytes()).hexdigest()
            or geometry["planning_sha256"] != sha256((SAMPLE / "meshes64" / f"{code}.bin").read_bytes()).hexdigest()
            or geometry["axes"] != [a["axis"] for a in axes]
            or any(p["sha256"] != digest for p in witnesses)):
        raise ValueError(f"{code}: stale direction graph or witness")
    fits = read("fit", code) if use_fit else []
    graphs = make_graphs(axes, edges, audit, fits, vetoes, parts, witnesses)
    raw = make_graphs(axes, edges, audit, [], vetoes, parts, witnesses) if fits else graphs
    single = solve(parts, graphs, 1)
    groups = solve(parts, graphs, len(parts))
    [fixed] = [p["id"] for p in parts if p["fixed"]]
    active = {p["id"] for p in parts}
    for step in groups["steps"]:
        d = step["direction"]
        moving = set(step["ids"])
        if not moving <= active or fixed in moving:
            raise ValueError("Step moves a missing or fixed part")
        active -= moving
        if any(i in moving and j in active for i, j in graphs[d]["edges"]):
            raise ValueError("Step still has a blocker")
        step["kind"] = axes[d // 2]["kind"]
        start, end = ("b", "a") if d % 2 else ("a", "b")
        step["fits"] = [f for f in fits if f["direction"] == d // 2
                        and f[start] in moving and f[end] in active]
        step["supports"] = [[i, j] for p in audit["pairs"] if p["status"] == "uncertain"
                            for i, j in [(p["a"], p["b"]), (p["b"], p["a"])]
                            if i in moving and j in active]
    if active != {fixed, *groups["blocked"]}:
        raise ValueError("Inconsistent final state")
    stops = {}
    for i in groups["blocked"]:
        choices = [[b for a, b in g["edges"] if a == i and b in active] for g in graphs]
        k = min(range(len(graphs)), key=lambda j: len(choices[j]))
        if not choices[k]:
            raise ValueError(f"{code}: part {i} is still free")
        stops[i] = dict(axis=graphs[k]["axis"], blockers=choices[k])
    stats = dict(mesh_single=len(solve(parts, raw, 1)["steps"]),
                 world_single=len(solve(parts, graphs[:6], 1)["steps"]),
                 single=len(single["steps"]), removed=len(parts) - len(active),
                 grouped=sum(len(s["ids"]) for s in groups["steps"] if len(s["ids"]) > 1),
                 fit_count=sum(len(s["fits"]) for s in groups["steps"]))
    result = dict(id=code, sha256=digest, fixed=fixed, audit=audit["counts"],
                  mesh_sha256=geometry["mesh_sha256"], planning_sha256=geometry["planning_sha256"],
                  open_shells=geometry["open_shells"],
                  axes=len(axes), witnesses=witnesses, vetoes=vetoes, single_complete=single["complete"],
                  stats=stats, stops=stops, **groups)
    save("plans", code, result)
    print(code, *stats.values(), "left", len(stops), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--meshes", type=Path, default=ROOT / "target/grabcad-lab/meshes")
    parser.add_argument("--sweep-only", action="store_true", help="prepare raw edges before fit.py")
    parser.add_argument("--no-fit", action="store_true", help="use triangle sweeps alone")
    parser.add_argument("--veto", type=Path, help="additional per-case [axis, a, b] obstructions")
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    ids = args.ids or [f"{i:02}" for i in range(1, 21)]
    veto = json.loads(args.veto.read_text()) if args.veto else {}
    if args.sweep_only:
        with ThreadPoolExecutor(6) as pool:
            list(pool.map(lambda c: sweep(c, args.meshes), ids))
        return
    print("id mesh_single world_single single removed grouped fit_count")
    for code in ids:
        plan(code, args.meshes, not args.no_fit, veto.get(code, []), read("witness", code))


if __name__ == "__main__":
    main()
