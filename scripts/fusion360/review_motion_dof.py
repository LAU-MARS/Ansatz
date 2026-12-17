"""Recheck each dof_mismatch from bench_reliability at every accepted pose.

Retain the original labels. This diagnostic does not rerun the motion gate.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess

if __name__ == "__main__":
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[variable] = "1"

import numpy as np

from bench import DATA, GEOMETRY_TOL
from bench_check import Checker, angular_coordinate, direction, poses
from bench_incremental import check_members
from bench_reliability import census, driver, key, mapping, sha, stroke, validate_stroke
from bench_tracking import PathChecker, representatives, trace
from compare_reliability import measured


def twist_gradient(ra, rb, n):
    """World angular derivative of Checker.measure's transverse atan2."""
    u = direction(n, "u")
    v = np.cross(n, u)
    a, b, c, d = ra @ u, ra @ v, rb @ u, rb @ v
    x, y = a @ c + b @ d, b @ c - a @ d
    if math.hypot(x, y) < 1e-20:
        raise ValueError("undefined twist derivative")
    dx = np.cross(c, a) + np.cross(d, b)
    dy = np.cross(c, b) - np.cross(d, a)
    return (x * dy - y * dx) / (x * x + y * y)


def dofs(checker, current, joint, channel):
    """Instantaneous mobility at relative SVD thresholds 1e-11, 1e-10, 1e-9.

    Use body B's current anchor as the common velocity point. This accounts
    for the moving frame A even with nonzero in-plane or axial translation.
    Scalar drives keep PathChecker's exact tree reduction. Named drives use
    the full system, including the residual freedoms of the driven joint.
    """
    bodies, joints, base = set(current), checker.joints, 0
    if isinstance(checker, PathChecker):
        bodies, joints, base = checker.core, checker.core_joints, checker.tree_dof
    free = sorted(bodies - checker.fixed)
    width = 6 * len(free)
    if not free or not joints:
        return (base + width,) * 3
    columns = {i: slice(6 * k, 6 * k + 6) for k, i in enumerate(free)}
    matrix = np.zeros((6 * len(joints), width))
    eye = np.eye(3)
    for index, (j, a, b, axis, p) in enumerate(joints):
        ra = current[a][1]
        tb, rb = current[b]
        point = tb + rb @ (p - checker.start[b][0])
        n = ra @ axis
        along = np.outer(n, n)
        across = eye - along
        linear, angular = {
            "revolute": (eye, across), "prismatic": (across, eye),
            "cylindrical": (across, across), "spherical": (eye, 0 * eye),
            "mate": (along, across),
        }[j["type"]]
        if j["id"] == joint:
            if channel is None:
                linear = angular = eye
            else:
                # Choose the transverse basis at import, then move it with A.
                local = direction(axis, channel)
                if angular_coordinate(channel):
                    g = twist_gradient(ra, rb, local)
                    angular = angular + np.outer(g, g) / (g @ g)
                else:
                    u = ra @ local
                    linear = linear + np.outer(u, u)
        for sign, body in ((-1, a), (1, b)):
            if body in columns:
                cross = np.cross(eye, point - current[body][0]).T
                matrix[index*6:index*6+6, columns[body]] = sign * np.block(
                    [[linear, linear @ cross], [0 * eye, angular]])
    triples = matrix.reshape(len(matrix), -1, 3)
    scale = np.linalg.norm(triples, axis=(0, 2))
    triples /= np.where(scale > 0, scale, 1)[None, :, None]
    s = np.linalg.svd(matrix, compute_uv=False)
    return tuple(base + width - int(np.count_nonzero(s > s[0] * t))
                 for t in (1e-11, 1e-10, 1e-9))


def inspect(scene, row, paths):
    joint, channel = row["driver"], row["coordinate"]
    c = Checker(scene) if channel else PathChecker(dict(scene, driver=joint))
    initial = c.mobility(joint, channel) if channel else c.dof_at(c.start)
    previous = raw = poses(scene["rawModel"]["entities"])
    phases, frames = {}, []
    for leg, (target, path) in enumerate(zip(stroke(row), paths)):
        result = path["result"]
        if result["requested"] != target or result["steps"] != len(path["frames"]):
            raise ValueError("inconsistent replay")
        for frame in path["frames"]:
            report, value = frame["report"], frame["applied"]
            current = poses(report["entities"])
            check_members(c.start, raw, scene["welds"], current, report["stats"], previous)
            pose = representatives(c, current)
            if channel:
                cm, rad, hits = c.verify(pose, joint, value, channel, phases=phases)
            else:
                cm, rad, hits = c.step(pose, value)
            tight, live, loose = dofs(c, pose, joint, channel)
            reported = report["dof_remaining"]
            frames.append(dict(leg=leg, value=value, reported=reported, live=live,
                               at1eMinus11=tight, at1eMinus9=loose, originalExpected=initial if channel else live,
                               outcome=report["outcome"], errorCm=float(cm), errorRad=float(rad), hits=hits))
            previous = current
    if not frames:
        raise ValueError("no accepted frames")
    ok = all(f["outcome"] == "converged" and not f["hits"]
             and max(f["errorCm"], f["errorRad"]) <= GEOMETRY_TOL for f in frames)
    return dict(initial=initial, frames=frames, geometryAndOutcomeOK=ok,
                reachedAll=paths[-1]["result"]["reached"],
                originalMismatches=sum(f["reported"] != f["originalExpected"] for f in frames),
                dynamicMismatches=sum(f["reported"] != f["live"] for f in frames),
                sensitiveFrames=sum(f["at1eMinus11"] != f["at1eMinus9"] for f in frames))


def review(row, args):
    scene = mapping(args.audit / "maps" / (row["id"] + ".json"), row["mappingSha256"])
    validate_stroke(row, scene)
    try:
        paths = trace(args.cli, args.timeout, dict(scene, driver=driver(row)), stroke(row))
        return dict(row, **inspect(scene, row, paths))
    except (ValueError, KeyError, TypeError, ArithmeticError, np.linalg.LinAlgError,
            subprocess.TimeoutExpired) as exc:
        return dict(row, error=str(exc)[:500])


def summarize(rows):
    done = [r for r in rows if "frames" in r]
    return dict(requests=len(rows), errors=len(rows)-len(done),
                frames=sum(len(r["frames"]) for r in done),
                dynamicAgreement=sum(not r["dynamicMismatches"] for r in done),
                geometryOrOutcomeErrors=sum(not r["geometryAndOutcomeOK"] for r in done),
                incompleteTravel=sum(not r["reachedAll"] for r in done),
                **{k: sum(r[k] for r in done) for k in
                   ("originalMismatches", "dynamicMismatches", "sensitiveFrames")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="completed bench_reliability result directory")
    parser.add_argument("--audit", type=Path, default=DATA / "full-audit")
    parser.add_argument("--cli", required=True, type=Path, help="same binary used by the measurement")
    parser.add_argument("--out", type=Path, help="new JSON file, default RUN/dof-review.json")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--timeout", type=float, default=90.)
    args = parser.parse_args()
    if args.workers <= 0 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("invalid timeout or parallelism")
    suite = json.loads((args.run / "summary.json").read_bytes())["suite"]
    measured_rows, source = measured(args.run, {key(r): r for r in census(args.audit, suite)})
    if sha(args.cli.read_bytes()) != source["solver"]:
        parser.error("CLI differs from measurement")
    todo = sorted((r for r in measured_rows.values() if r["status"] == "dof_mismatch"), key=key)
    print("Replaying", len(todo), "requests", flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(lambda r: review(r, args), todo))
    if sha(args.cli.read_bytes()) != source["solver"]:
        raise ValueError("CLI changed during replay")
    counts = summarize(rows)
    by_kind = {k: summarize([r for r in rows if bool(r["coordinate"]) == (k == "named")])
               for k in ("named", "scalar")}
    output = args.out or args.run / "dof-review.json"
    data = json.dumps(dict(source=source, counts=counts, byKind=by_kind, cases=rows),
                      indent=2, allow_nan=False)
    with output.open("x", encoding="utf8") as f:
        f.write(data + "\n")
    print(output, counts, by_kind)
    if counts["errors"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
