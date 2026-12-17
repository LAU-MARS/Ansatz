"""Check Gallery cylinder travel with both installation frames available.

The bounds suite requests each reachable-side endpoint and back, then separately
requests overtravel on every bounded side. The short suite sweeps all candidate
coordinates of these assemblies. A stop needs an independent witness.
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

if __name__ in ("__main__", "__mp_main__"):
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"

from bench import DATA, ROOT, save
from bench_check import Checker, angular_coordinate
from bench_coordinates import evaluate
from bench_drives import attempt, targets_for
from fusion_adapter import convert, joint_type, records


# Frozen IDs of the two-frame subset of the eleven downloaded volumes. Targets
# are derived from each assembly, never from an earlier CLI's reported state.
BOUNDED = "5eb426c1c1dfcc79e4c520bd7f09be64a778f3a025a0ae60e3fca3097d72f64b"
ALL = "872981ea298b48cff1b9ad52a33039a75a927f6d4fb63962298c960a38f50d52"


def digest(keys):
    return hashlib.sha256("\n".join(sorted(keys)).encode()).hexdigest()


def population(folder):
    mapped, unresolved, bounded, axes = [], [], [], []
    inventory = json.loads((folder / "inventory.json").read_bytes())
    for volume, item in sorted(inventory["verified"].items()):
        for sample, meta in sorted(item["samples"].items()):
            if "Cylindrical" not in meta["types"]:
                continue
            raw = (folder / volume / sample / "assembly.json").read_bytes()
            if hashlib.sha256(raw).hexdigest() != meta["sha256"]:
                raise ValueError(f"changed source {sample}")
            source = json.loads(raw)
            expected = sum(1 for j in records(source) if joint_type(j) == "Cylindrical"
                           for name, spec in j["joint_motion"].items() if name.endswith("_limits")
                           and (spec["is_minimum_value_enabled"] or spec["is_maximum_value_enabled"]))
            if not expected:
                continue
            scene = convert(sample, source)
            if any(j.get("unmappedLimits") for j in scene["joints"]):
                unresolved.append(sample)
                continue
            count = 0
            for j in scene["joints"]:
                for channel in j.get("coordinateLimits", {}):
                    if channel not in j["coordinates"]:
                        raise ValueError(f"missing {sample} {j['id']}.{channel}")
                    count += 1
                    bounded.append(f"{sample}/{j['id']}.{channel}")
                for channel in ([""] if j["drivable"] else j["coordinates"]):
                    axes.append(f"{sample}/{j['id']}.{channel}")
            if count != expected:
                raise ValueError(f"missing source bound on {sample}")
            mapped.append((volume, scene))
    if (len(mapped) != 34 or len(unresolved) != 8 or digest(bounded) != BOUNDED
            or digest(axes) != ALL):
        raise ValueError("changed Gallery cylinder population")
    return mapped, unresolved


def probes(joint, axis, suite):
    angular = angular_coordinate(axis)
    extent, excess = (math.radians(5), math.radians(.001)) if angular else (.1, .0001)
    limits = joint.get("coordinateLimits", {}).get(axis, {})
    for sign, key in [(-1, "min"), (1, "max")]:
        edge = limits.get(key)
        if edge is None:
            yield sign, "probe", sign * extent
            continue
        if sign * edge < 0. or not math.isfinite(edge):
            raise ValueError("invalid mapped cylinder interval")
        if edge:
            if suite == "bounds" or abs(edge) <= extent:
                yield sign, "bound", edge
            else:
                yield sign, "probe", sign * extent
        if suite == "bounds" or not edge:
            yield sign, "guard", edge + sign * excess


def check(task):
    cli, timeout, suite, volume, scene, j = task
    base = dict(id=scene["id"], volume=volume, driver=j["id"], joint=j["name"])
    if j["drivable"]:
        for sign in (-1, 1):
            targets, end = targets_for(j, "short", sign, 360., 10.)
            if not targets:
                targets, end = targets_for(j, "full", sign, 360., 10.)
            result = attempt(cli, timeout, dict(scene, driver=j["id"]), targets, end)
            yield dict(base, coordinate=None, sign=sign, **result)
        return
    checker = Checker(scene)
    for axis in j["coordinateLimits"] if suite == "bounds" else j["coordinates"]:
        expected = checker.mobility(j["id"], axis)
        for sign, end, target in probes(j, axis, suite):
            row = dict(base, coordinate=axis, sign=sign, endpoint=end, target=target,
                       limit=j.get("coordinateLimits", {}).get(axis))
            try:
                result = evaluate(cli, timeout, scene, j["id"], axis, target, checker, expected)
                if (end == "guard" and result["status"] == "passed"
                        or end != "guard" and result["status"] == "blocked_active"):
                    raise ValueError("active stop disagrees with requested endpoint")
                row.update(result)
            except subprocess.TimeoutExpired:
                row.update(status="timeout")
            except (ValueError, KeyError, OSError, TypeError) as exc:
                row.update(status="evaluation_error", detail=str(exc)[:350])
            yield row


def run(task):
    return list(check(task))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--volumes", type=Path, default=DATA / "volumes")
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" /
                        ("ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"))
    parser.add_argument("--suite", choices=["bounds", "short"], default="bounds")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--timeout", type=float, default=35.)
    args = parser.parse_args()
    if not args.cli.is_file() or not math.isfinite(args.timeout) or args.timeout <= 0 or args.workers < 1:
        parser.error("expected a CLI binary, positive finite timeout and positive worker count")
    sha = hashlib.sha256(args.cli.read_bytes()).hexdigest()
    mapped, unresolved = population(args.volumes)
    tasks = [(args.cli, args.timeout, args.suite, volume, s, j) for volume, s in mapped for j in s["joints"]
             if (j.get("coordinateLimits") if args.suite == "bounds" else j["drivable"] or j["coordinates"])]
    with ProcessPoolExecutor(args.workers) as pool:
        cases = [r for group in pool.map(run, tasks) for r in group]
    if sha != hashlib.sha256(args.cli.read_bytes()).hexdigest():
        raise ValueError("CLI changed during sweep")
    counts = Counter(r["status"] for r in cases)
    guards = Counter(r["status"] for r in cases if r["endpoint"] == "guard")
    result = dict(suite=args.suite, solverSha256=sha, testedAssemblies=len(mapped),
                  unresolvedAssemblies=unresolved, tests=len(cases), counts=counts, guards=guards)
    print(json.dumps(result))
    save(args.output or DATA / f"cylinder-{args.suite}.json", dict(result, cases=cases))
    if (set(counts) - {"passed", "blocked_active", "blocked_geometry", "locked_coordinate", "blocked_limit"}
            or set(guards) - {"blocked_active"}):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
