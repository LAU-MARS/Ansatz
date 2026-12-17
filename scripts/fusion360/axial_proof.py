"""Independent finite-motion invariant for axial inputs in Fusion mappings.

For local unit axis n let N = R_a n. A parallel revolute and a zero-roll
orthogonal slider both preserve R_i n along a path. Their joint point gap
has zero projection onto N, so N·(t_j - t_i) = n·(p_i - p_j) for local
anchors p_i, p_j. Summing gives a constant slide at the queried endpoints.
N may move in world space. No linearization or stationary support is needed.
One free transverse cylinder can bridge two such paths. Its two ends already
share N by propagation from the driver, so its slide contributes zero along
N. Conversely, an alternate path preserving a second orthogonal axis fixes
the relative rotation across a cylinder regardless of axial travel.

The proof concerns the exact exported model. Never use an angular epsilon:
even a tiny tilt can produce substantial motion at a long lever or stroke.
"""
from collections import Counter, deque
from fractions import Fraction
import math

GEOMETRY_TOL = 1e-7


def _zero(joint, coordinate):
    limits = joint.get("coordinateLimits", {}).get(coordinate, {})
    return limits.get("min") == limits.get("max") == 0.


def _frame(joint, k, positions):
    """Require matching frames in both the source mapping and equations."""
    if k["type"] != joint["type"] or k["type"] not in ("revolute", "prismatic", "cylindrical"):
        return False
    if joint.get("unmappedLimits") or joint.get("internal"):
        return False
    axis = joint["axis"]
    if (len(axis) != 3 or not all(math.isfinite(v) for v in axis)
            or not math.isclose(math.hypot(*axis), 1., rel_tol=1e-12)):
        return False
    for side in ("a", "b"):
        if k[side] != joint[side] or k[side] not in positions:
            return False
        end = k[side + "_axis"]
        pos = positions[k[side]]
        if any(end["direction"][v] != axis[i] or not math.isfinite(end["origin"][v])
               or end["origin"][v] != joint["origin"][i] - pos[v]
               for i, v in enumerate("xyz")):
            return False
    if k.get("offset", 0.) != 0. or k.get("roll", 0.) != 0.:
        return False
    # Explicit prismatic or cylindrical reference pairs must have zero
    # relative phase. A revolute's roll is free.
    return k["type"] == "revolute" or k.get("a_ref") == k.get("b_ref")


def prove(scene, driver, coordinate, target):
    """Return a path witness for a nonzero target, or None if inconclusive.

    A prior zero command is harmless. Neither a reported stop nor a Jacobian
    rank is an input. Only zero-width limits at the datum are substitutions.
    """
    if not math.isfinite(target) or abs(target) <= GEOMETRY_TOL or scene.get("sourceIssues"):
        return None
    joints = {j["id"]: j for j in scene["joints"]}
    active = joints.get(driver)
    if (not active or len(joints) != len(scene["joints"])
            or (active["type"], coordinate) not in (("cylindrical", "slide"),
                                                    ("cylindrical", "rotation"), ("prismatic", None))):
        return None
    n = active["axis"]
    if len(n) != 3 or sorted(map(abs, n)) != [0., 0., 1.]:
        return None
    index = next(i for i in range(3) if n[i])
    raw = scene["rawModel"]
    equations = {c["id"]: c["kind"] for c in raw["constraints"]}
    if len(equations) != len(raw["constraints"]) or driver not in equations:
        return None
    # Welds preserve relative translations in the common import frame. Work
    # directly with raw anchors, independent of the solver's weld reduction.
    positions = {}
    for e in raw["entities"]:
        pose = e["geometry"]["pose"]
        if pose["rotation"]["vector"] != [0., 0., 0.]:
            return None
        positions[e["id"]] = pose["translation"]
    source = equations[driver]
    if len(positions) != len(raw["entities"]) or not _frame(active, source, positions):
        return None
    indices = [i for i in range(3) if i != index] if coordinate == "rotation" else [index]
    for i in indices:
        witness = _path(scene, joints, equations, positions, driver, coordinate, target, i)
        if witness:
            return witness
    return None


def _path(scene, joints, equations, positions, driver, coordinate, target, index):
    active, source = joints[driver], equations[driver]
    n = active["axis"]
    rotation = coordinate == "rotation"
    component = "xyz"[index]
    graph = {i: [] for i in positions}
    for a, b in scene["welds"]:
        gap = Fraction(positions[b][component]) - Fraction(positions[a][component])
        graph[a].append((b, None, gap))
        graph[b].append((a, None, -gap))

    def offset(k):
        return (Fraction(k["a_axis"]["origin"][component])
                - Fraction(k["b_axis"]["origin"][component]))

    transverse = set()
    for i, j in sorted(joints.items()):
        if i == driver or i not in equations or not _frame(j, equations[i], positions):
            continue
        axis, kind = j["axis"], j["type"]
        parallel = abs(axis[index]) == 1. and sum(v != 0. for v in axis) == 1
        if kind == "cylindrical":
            if parallel:
                if not rotation and not _zero(j, "slide"):
                    continue
            elif axis[index] != 0.:
                continue
            elif not _zero(j, "rotation"):
                if rotation:
                    continue
                transverse.add(i)
        elif (kind == "revolute" and not parallel
              or kind == "prismatic" and not rotation and axis[index] != 0.):
            continue
        a, b = j["a"], j["b"]
        gap = offset(equations[i])
        graph[a].append((b, i, gap))
        graph[b].append((a, i, -gap))
    # A single transverse cylinder can connect two paths that each preserve
    # N, since the driven joint itself preserves N between the two roots.
    start, end = (active["a"], False), active["b"]
    queue = deque([start])
    parent = {start: None}
    total = {start: Fraction(0)}
    while queue:
        node = queue.popleft()
        a, used = node
        if a == end:
            break
        for b, i, gap in graph[a]:
            nxt = (b, used or i in transverse)
            if nxt not in parent and not (used and i in transverse):
                parent[nxt] = (node, i)
                total[nxt] = total[node] + gap
                queue.append(nxt)
    else:
        return None
    value = Fraction(0) if rotation else (total[node] - offset(source)) * int(n[index])
    path = []
    while node != start:
        node, i = parent[node]
        if i is not None:
            path.append(i)
    gap = abs(Fraction(target) - value)
    if not path or abs(value) > GEOMETRY_TOL or gap <= GEOMETRY_TOL:
        return None
    return dict(kind="axial_invariant", joint=driver, coordinate=coordinate, target=target,
                value=float(value), gap=float(gap), path=list(reversed(path)), axis=n,
                normal="xyz"[index])


def main():
    """Review frozen cases only. Do not change any baseline or grade."""
    import argparse
    import json
    from pathlib import Path
    from bench import DATA, save
    from bench_reliability import census, manifest_hash, mapping

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", type=Path, default=DATA / "full-audit")
    parser.add_argument("--output", type=Path, default=DATA / "axial-proofs.json")
    args = parser.parse_args()
    rows = census(args.audit, "all")
    proven = []
    for r in sorted(rows, key=lambda row: row["id"]):
        if r["type"] not in ("cylindrical", "prismatic"):
            continue
        scene = mapping(args.audit / "maps" / (r["id"] + ".json"), r["mappingSha256"])
        witness = prove(scene, r["driver"], r["coordinate"], r["target"])
        if witness:
            proven.append(dict(r, proof=witness))
    counts = dict(manifest=manifest_hash(args.audit), total=len(rows),
                  baseline=Counter(r["baseline"] for r in rows),
                  witnesses=Counter(r["baseline"] for r in proven),
                  assemblies=len({r["id"] for r in proven}))
    print(json.dumps(counts))
    save(args.output, dict(counts, cases=proven))
    if counts["witnesses"]["passed"]:
        raise SystemExit("A path witness contradicts a successful baseline drive.")


if __name__ == "__main__":
    main()
