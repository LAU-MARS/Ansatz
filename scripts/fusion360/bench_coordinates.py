"""Exercise the named coordinates on mapped Fusion joints in both directions.

For each coordinate measure a short outbound and return stroke and a finite
travel probe. A geometric refusal needs independent source-frame evidence.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from axial_proof import prove as axial_proof
from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, ROOT, save
from bench_check import Checker, angular_coordinate, distance, poses
from bench_drives import inventory
from bench_incremental import check_members
from bench_tracking import cylinder_block, representatives, trace
from fusion_adapter import COORDINATES

VERIFIED = {"passed", "locked_coordinate", "blocked_geometry", "blocked_active", "blocked_limit"}


def cylinder_proof(checker, driver, coordinate, target):
    """Independent RCCR invariant and annulus test for a perpendicular slider.

    The connecting link's two nonparallel directions fix its orientation
    relative to the output arm. Therefore the transverse cylinder has no
    relative roll. Sliding it changes the distance from output pivot to
    parallel pin, which must fit the triangle with the crank and base.
    """
    if len(checker.joints) != 4:
        return None
    rev = [e for e in checker.joints if e[0]["type"] == "revolute"]
    cyl = [e for e in checker.joints if e[0]["type"] == "cylindrical"]
    if len(rev) != 2 or len(cyl) != 2:
        return None
    axis = rev[0][3]
    if np.linalg.norm(np.cross(axis, rev[1][3])) > 1e-12:
        return None
    p, s = sorted(cyl, key=lambda e: -abs(e[3] @ axis))
    if np.linalg.norm(np.cross(axis, p[3])) > 1e-12 or abs(axis @ s[3]) > 1e-12:
        return None
    link = set(p[1:3]) & set(s[1:3])
    base = set(rev[0][1:3]) & set(rev[1][1:3])
    if len(base) != 1 or len(link) != 1 or base & link:
        return None
    o, h = sorted(rev, key=lambda e: not bool(set(e[1:3]) & set(p[1:3])))
    if (set(o[1:3]) - base != set(p[1:3]) - link or set(h[1:3]) - base != set(s[1:3]) - link
            or len({b for e in checker.joints for b in e[1:3]}) != 4):
        return None
    if (driver, coordinate) in ((p[0]["id"], "slide"), (s[0]["id"], "rotation")):
        return dict(kind="invariant", value=0.)
    if (driver, coordinate) != (s[0]["id"], "slide"):
        return None

    def length(v):
        return float(np.linalg.norm(np.cross(axis, v)))

    fixed = length(h[4] - o[4])
    crank = length(p[4] - o[4])
    delta = (1 if s[2] in link else -1) * s[3]
    hp = p[4] - h[4]
    lower, upper = abs(fixed - crank), fixed + crank
    closest = float(np.clip(-hp @ delta, min(0., target), max(0., target)))
    for t in (target, closest):
        arm = length(hp + t * delta)
        if max(lower - arm, arm - upper) > GEOMETRY_TOL * max(1., upper):
            return dict(kind="triangle", minimum=lower, maximum=upper, actual=arm, at=t)
    return None


def evaluate(cli, timeout, scene, driver, channel, target, checker, expected, *, repetitions=1):
    """One uninterrupted session. Check every return, including intermediate zeros."""
    if repetitions < 1:
        raise ValueError("positive repetition count required")
    poses0 = poses(scene["rawModel"]["entities"])
    previous = poses0
    active = dict(scene, driver=f"{driver}.{channel}")
    targets = [target, 0.] * repetitions
    paths = trace(cli, timeout, active, targets)
    peak = rotation = applied = peak_cm = peak_rad = 0.
    phases = {}
    accepted = []
    steps = retries = 0
    for goal, path in zip(targets, paths):
        result = path["result"]
        frames = path["frames"]
        retries += result.get("retries", 0)
        if (result["requested"] != goal or result.get("coordinate") != channel
                or not math.isfinite(result["applied"])
                or result["steps"] != len(frames) or result["reached"] != (result["stopped"] is None)
                or (result["reached"] and (not frames or result["applied"] != goal
                                           or result["blocking_joint"] is not None))):
            raise ValueError("inconsistent target, coordinate or frame count")
        for frame in frames:
            value = frame["applied"]
            if not min(applied, goal) <= value <= max(applied, goal):
                raise ValueError("nonmonotone substep")
            if angular_coordinate(channel) and abs(value - applied) > math.radians(5) + GEOMETRY_TOL:
                raise ValueError("skipped angular phase")
            report = frame["report"]
            if report["outcome"] != "converged" or report["dof_remaining"] != expected:
                raise ValueError("substep outcome or mobility mismatch")
            coord, = report["coordinates"]
            if (coord["joint_id"] != driver or coord["coordinate"] != channel
                    or coord["target"] != value or not abs(coord["value"] - value) <= GEOMETRY_TOL):
                raise ValueError("coordinate state disagrees with applied command")
            current = poses(report["entities"])
            check_members(checker.start, poses0, scene["welds"], current, report["stats"], previous)
            cm, rad, hits = checker.verify(representatives(checker, current), driver, value,
                                           channel, phases=phases)
            peak = max(peak, cm, rad)
            rotation = max(rotation, distance(previous, current)[1])
            if peak > GEOMETRY_TOL or hits or rotation > math.radians(10) + GEOMETRY_TOL:
                raise ValueError(f"geometry, limits or rotation mismatch {peak}, {hits}, {rotation}")
            steps += 1
            applied, previous = value, current
            accepted.append(value)
        if not steps:
            # Rejection before the first substep can publish a measured zero
            # a few ulps from the command origin. Never relax accepted frames.
            measured = checker.measure(checker.start, driver, channel)
            if max(abs(measured), abs(result["applied"] - measured)) > 1e-10:
                raise ValueError("rejected trial changed the initial coordinate")
        elif result["applied"] != applied or (frames and result["report"] != frames[-1]["report"]):
            raise ValueError("last accepted frame mismatch")
        if not frames:
            current = poses(result["report"]["entities"])
            if set(current) != set(previous) or max(distance(previous, current)) > GEOMETRY_TOL:
                raise ValueError("rejected trial changed the accepted assembly")
        if not result["reached"]:
            proof = cylinder_proof(checker, driver, channel, goal)
            reason = result["stopped"]
            status = "unverified_stop"
            if (reason == "joint_limit" and result["blocking_joint"] == driver
                    and result.get("blocking_coordinate") == channel and goal == target):
                joint = next(j for j in scene["joints"] if j["id"] == driver)
                bound = joint.get("coordinateLimits", {}).get(channel, {}).get(
                    "max" if target > 0 else "min")
                if (bound is not None and abs(bound - result["applied"]) <= GEOMETRY_TOL
                        and abs(target) > abs(bound)):
                    status = "blocked_active"
                    proof = dict(kind="bound", joint=driver, coordinate=channel, bound=bound)
            elif reason == "joint_limit" and result.get("blocking_coordinate"):
                proof = cylinder_block(cli, timeout, active, checker, goal, result, accepted,
                                       phases, expected)
                if proof:
                    status = "blocked_limit"
            if (proof and goal == target and steps == 0 and applied == 0.
                    and result["blocking_joint"] is None):
                if (proof["kind"] == "invariant" and reason == "locked_coordinate"
                        and not steps and checker.mobility() == expected):
                    status = "locked_coordinate"
                if proof["kind"] == "triangle" and reason == "singular":
                    status = "blocked_geometry"
            if (reason == "locked_coordinate" and goal == target and not steps
                    and result["blocking_joint"] is None and result.get("axial_lock_path")):
                witness = axial_proof(scene, driver, channel, target)
                if witness and abs(result["applied"] - witness["value"]) <= GEOMETRY_TOL:
                    proof, status = witness, "locked_coordinate"
            stopped = dict(status=status, reason=reason, proof=proof, applied=result["applied"],
                           steps=steps, retries=retries)
            if status == "unverified_stop" and result.get("drive_probe"):
                stopped["driveProbe"] = result["drive_probe"]
            return stopped
        if goal == 0.:
            cm, rad = distance(poses0, previous)
            peak_cm, peak_rad = max(peak_cm, float(cm)), max(peak_rad, rad)
    drift = max(peak_cm, peak_rad)
    return dict(status="passed" if drift <= DRIFT_TOL else "return_drift",
                maxError=peak, drift=drift, maxStepDeg=math.degrees(rotation), steps=steps,
                peakReturnCm=peak_cm, peakReturnRad=peak_rad, retries=retries)


def run_scene(job):
    path, digest, cli, timeout, joint_id = job
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("mapping changed during sweep")
    scene = json.loads(raw)
    checker = Checker(scene)
    rows = []
    for j in scene["joints"]:
        if j["id"] != joint_id or j["type"] not in COORDINATES or j["internal"]:
            continue
        if all(checker.rep.get(j[k], j[k]) in checker.fixed for k in ("a", "b")):
            continue
        if tuple(j["coordinates"]) != COORDINATES[j["type"]]:
            raise ValueError("coordinate inventory differs from mapping")
        if j["min"] is not None or j["max"] is not None:
            raise ValueError("a named coordinate has unmapped limits")
        for channel in j["coordinates"]:
            expected = checker.mobility(j["id"], channel)
            for profile, angle, slide in (("short", 5., .1), ("full", 360., 10.)):
                for sign in (-1, 1):
                    target = sign * (math.radians(angle) if angular_coordinate(channel) else slide)
                    row = dict(id=scene["id"], joint=j["name"], driver=j["id"], coordinate=channel,
                               profile=profile, target=target, expectedDof=expected)
                    try:
                        row.update(evaluate(cli, timeout, scene, j["id"], channel, target, checker, expected))
                    except (KeyError, TypeError, ValueError, subprocess.TimeoutExpired) as error:
                        row.update(status="evaluation_error", detail=str(error))
                    if row["status"] not in VERIFIED:
                        print(row, flush=True)
                    rows.append(row)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", type=Path, default=DATA / "bench")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--timeout", type=float, default=60.)
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument("--sample", action="append")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0 or args.workers <= 0:
        parser.error("expected a positive timeout and worker count")
    _, hashes, _ = inventory(args.bench, args.sample)
    solver = hashlib.sha256(args.cli.read_bytes()).hexdigest()
    jobs = []
    for key, digest in hashes.items():
        path = args.bench / key / "mapping.json"
        scene = json.loads(path.read_bytes())
        jobs.extend((path, digest, args.cli, args.timeout, j["id"]) for j in scene["joints"]
                    if j["type"] in COORDINATES)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records = [r for rows in pool.map(run_scene, jobs) for r in rows]
    if solver != hashlib.sha256(args.cli.read_bytes()).hexdigest():
        raise ValueError("solver changed during sweep")
    counts = {p: dict(Counter(r["status"] for r in records if r["profile"] == p))
              for p in ("short", "full")}
    total = len({(r["id"], r["driver"], r["coordinate"]) for r in records})
    print(total, counts)
    save(args.output or args.bench / "coordinates.json",
         dict(coordinates=total, counts=counts, solverSha256=solver, mappingSha256=hashes,
              method=dict(geometryTolerance=GEOMETRY_TOL, driftTolerance=DRIFT_TOL,
                          shortDeg=5, shortCm=.1, unboundedProbeDeg=360, unboundedProbeCm=10),
              records=records))
    if not total or len(records) != 4 * total or any(r["status"] not in VERIFIED for r in records):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
