"""Seeded spatial tracking stress test, independent of the 22 reference paths.

Each mode starts at the same input angle and is compared against geometry in
the original world frame. A negative sampled clearance witnesses an impossible
pose. A positive finite scan does not prove the entire path is traversable.
"""

import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from bench import GEOMETRY_TOL, save
from bench_check import distance, poses
from bench_spatial import Loop, invoke, require, verify_geometry
from spatial_cases import OUTPUT, ROOT, _four_bar, _joint, _scene, _xyz


SAMPLES = 251


def mechanisms(seed, count):
    rng = np.random.default_rng(seed)

    def direction():
        return rng.normal(size=3)

    def point():
        return rng.uniform(-8., 8., 3)

    for kind in ("spherical_4r", "rssr"):
        for i in range(count):
            key = f"{kind}-{i:03d}"
            if kind == "spherical_4r":
                scene = _four_bar(key, [direction() for _ in range(4)], (-180., 180.), False)
            else:
                joints = [_joint(1, 1, 2, point(), direction()), _joint(2, 2, 3, point()),
                          _joint(3, 3, 4, point()), _joint(4, 1, 4, point(), direction())]
                scene = _scene(key, joints, (-180., 180.))
            extent = .15 if i % 2 else math.pi
            yield scene, float(rng.uniform(-extent, extent)), bool(i & 2), bool(i & 4)


def reframe(scene, rng, reverse, weld):
    """Express pivots in independent local frames, with optional welded members."""
    variant = deepcopy(scene)
    model = variant["input"]["model"]
    joints = {c["id"]: c["kind"] for c in model["constraints"]}
    pairs = []
    for j in scene["pivots"]:
        k = joints[j["id"]]
        if reverse:
            k["a"], k["b"] = k["b"], k["a"]
        if weld:
            for end in "ab":
                member = 100 + len(pairs)
                pairs.append([member, k[end]])
                model["entities"].append(dict(id=member, geometry=dict(type="rigid3")))
                k[end] = member
    if pairs:
        variant["input"]["welds"] = pairs
        model["entities"].reverse()
    for body in model["entities"]:
        # Weld reduction requires world-aligned seed frames.
        vector = [0., 0., 0.] if weld else rng.uniform(-1.5, 1.5, 3).tolist()
        body["geometry"]["pose"] = dict(translation=_xyz(rng.uniform(-10., 10., 3)),
                                        rotation=dict(vector=vector))
    initial = poses(model["entities"])
    for j in scene["pivots"]:
        k, p = joints[j["id"]], np.array(j["point"])
        for end in "ab":
            t, r = initial[k[end]]
            if j["axis"] is None:
                k[end+"_point"] = _xyz(r.T @ (p-t))
            else:
                n = np.array(j["axis"])
                ref = np.cross(n, np.eye(3)[np.argmin(np.abs(n))])
                # Nonzero origin separation along the same physical line.
                q = p + n * (2. if end == "a" else .5)
                k["offset"] = 1.5
                k[end+"_axis"] = dict(origin=_xyz(r.T @ (q-t)), direction=_xyz(r.T @ n))
                k[end+"_ref"] = _xyz(r.T @ ref)
    return variant, initial


def world_poses(variant, initial, entities):
    """Remove the local frame changes. Welded members must move together."""
    current = poses(entities)
    require(current.keys() == initial.keys(), "wrong body set")
    for i, (p, r) in initial.items():
        t, v = current[i]
        current[i] = t - v @ r.T @ p, v @ r.T
    for member, body in variant["input"].get("welds", []):
        error = distance({body: current.pop(member)}, current)
        require(max(error) <= GEOMETRY_TOL, "weld drift")
    return current


def check(scene, loop, variant, initial, paths, target, blocked, side, sign):
    previous = last = None
    frames = 0
    tip_error = 0.
    for path, requested, stop in zip(paths, [0., sign*target], [False, blocked], strict=True):
        result = path["result"]
        require(result["requested"] == requested and result["reached"] == (not stop),
                "sampled path disagrees with reach state")
        require(result["stopped"] == ("singular" if stop else None), "unexpected stop reason")
        require(len(path["frames"]) == result["steps"] and bool(path["frames"]) != stop,
                "missing substeps or partial progress into a blocked sweep")
        for frame in path["frames"]:
            report = frame["report"]
            require(report["outcome"] == "converged", "unconverged substep")
            t = sign*frame["applied"]
            current = world_poses(variant, initial, report["entities"])
            verify_geometry(scene, current, t)
            branch, = frame["branches"]
            _, err = loop.verify(t, current, side, branch)
            tip_error = max(tip_error, err)
            if previous is not None:
                require(distance(previous, current)[1] <= math.radians(10)+GEOMETRY_TOL,
                        "excessive body rotation")
            previous, last = current, frame
            frames += 1
        require(result["report"] == last["report"]
                and abs(last["applied"]-result["applied"]) <= GEOMETRY_TOL
                and abs(result["applied"]-(0. if stop else requested)) <= GEOMETRY_TOL,
                "wrong final frame")
        branch, = result["branches"]
        loop.verify(sign*result["applied"], previous, side, branch)
    return dict(frames=frames, maxTipError=tip_error, reached=not blocked)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--output", type=Path, default=OUTPUT / "stress.json")
    parser.add_argument("--seed", type=int, default=19)
    parser.add_argument("--per-kind", type=int, default=80)
    parser.add_argument("--timeout", type=float, default=60.)
    args = parser.parse_args()
    if not args.cli.is_file() or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected CLI path and positive finite timeout")
    if args.seed < 0 or args.per_kind <= 0:
        parser.error("expected nonnegative seed and positive count")
    rng = np.random.default_rng([args.seed, 1])
    cases = []
    for scene, target, reverse, weld in mechanisms(args.seed, args.per_kind):
        loop = Loop(scene, 2)
        clearance, witness = min((loop.clearance(t), t) for t in np.linspace(0., target, SAMPLES))
        blocked = clearance <= 0.
        sign = -1 if reverse else 1
        variant, initial = reframe(scene, rng, reverse, weld)
        for side in (-1, 1):
            case = dict(key=scene["key"], side=side, reversed=reverse, welded=weld,
                        targetRad=target, minSampleClearance=clearance, minAtRad=witness)
            try:
                paths = invoke(args.cli, args.timeout, variant, [side], [0., sign*target], blocked)
                case.update(check(scene, loop, variant, initial, paths, target, blocked, side, sign))
                case["passed"] = True
            except (ValueError, KeyError, TypeError, subprocess.TimeoutExpired) as e:
                case.update(passed=False, error=str(e))
                print(scene["key"], side, str(e), flush=True)
            cases.append(case)
    counts = dict(assemblies=2*args.per_kind, modes=len(cases), passed=sum(c["passed"] for c in cases),
                  frames=sum(c.get("frames", 0) for c in cases),
                  reached=sum(c.get("reached") is True for c in cases),
                  stops=sum(c.get("reached") is False for c in cases))
    save(args.output, dict(counts=counts, cases=cases, seed=args.seed, samplesPerSweep=SAMPLES,
                           solverSha256=hashlib.sha256(args.cli.read_bytes()).hexdigest(),
                           numpyVersion=np.__version__, scope=__doc__))
    print(json.dumps(counts))
    if counts["passed"] != counts["modes"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
