"""Sweep every mapped revolute and prismatic coordinate in fresh track sessions.

Short and long retain the original preferred direction and independently
replay unsuccessful strokes in reverse when allowed. Full runs both directions
to the actual bound or a finite probe on each unbounded side. A witnessed stop
is a verified rejection and never counted as successful motion.
"""

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

if __name__ in ("__main__", "__mp_main__"):
    # The process pool provides the parallelism. Keep each small SVD serial.
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[variable] = "1"

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, ROOT, save, stroke
from bench_incremental import cycle_drivers
from bench_tracking import evaluate


PROFILES = ("short", "long", "full")
VERIFIED = {"passed", "blocked_limit", "blocked_geometry", "blocked_active"}


def targets_for(joint, profile, sign, degrees, slide_cm):
    """Return targets in snapshot-relative radians or cm, and endpoint source."""
    bound = joint["max" if sign > 0 else "min"]
    rotational = joint["type"] == "revolute"
    if bound is not None and (not math.isfinite(bound) or sign * bound < 0.):
        raise ValueError("zero lies outside the active travel interval")
    if profile == "full":
        if bound == 0.:
            # A zero-distance round trip would be vacuous. Request a small
            # overtravel and require an explicit rejection at the active bound.
            return [0., sign * (math.radians(.001) if rotational else .0001)], "guard"
        extent = math.radians(degrees) if rotational else slide_cm
    elif profile == "long":
        extent = math.radians(90) if rotational else 1.
    else:
        extent = math.radians(5) if rotational else .1
    amount = sign * extent
    endpoint = "probe"
    if bound is not None and (profile == "full" or abs(bound) <= extent):
        amount = bound
        endpoint = "bound"
    if not amount:
        return None, "no_travel"
    return [0., amount / 2, amount, amount / 2, 0.], endpoint


def attempt(cli, timeout, scene, targets, endpoint):
    try:
        run = evaluate(cli, timeout, scene, targets)
        if (endpoint == "guard") != (run["status"] == "blocked_active"):
            raise ValueError("active bound response disagrees with requested travel")
        return dict(run, endpoint=endpoint)
    except (ValueError, KeyError, TypeError, OSError, subprocess.TimeoutExpired) as error:
        return dict(status="evaluation_error", endpoint=endpoint, targets=targets,
                    detail=str(error)[:500])


def run_driver(job):
    path, digest, driver, profiles, degrees, slide_cm, cli, timeout = job
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"mapping changed during sweep: {path}")
    mapping = json.loads(data)
    joint = next(j for j in mapping["joints"] if j["id"] == driver)
    base = dict(id=mapping["id"], driver=driver, joint=joint["name"], jointType=joint["type"],
                isLoop=any(j["id"] == driver for j in cycle_drivers(mapping)),
                primary=driver == mapping["driver"], isPinSlot=joint["name"].startswith("PinSlot"),
                min=joint["min"], max=joint["max"])
    scene = dict(mapping, driver=driver)
    original = stroke(joint)
    records = []
    for profile in profiles:
        if profile != "full" and original is None:
            records.append(dict(base, profile=profile, status="no_stroke"))
            continue
        signs = (-1, 1) if profile == "full" else (1 if original[2] > 0 else -1,)
        for sign in signs:
            targets, endpoint = targets_for(joint, profile, sign, degrees, slide_cm)
            if profile == "short" and targets != original:
                raise ValueError("short profile diverged from the original stroke")
            record = dict(base, profile=profile, sign=sign)
            record.update(attempt(cli, timeout, scene, targets, endpoint))
            if profile != "full" and record["status"] != "passed":
                reverse, source = targets_for(joint, profile, -sign, degrees, slide_cm)
                if reverse:
                    record["reverse"] = attempt(cli, timeout, scene, reverse, source)
            records.append(record)
    return records


def totals(records):
    reverse = [r["reverse"] for r in records if "reverse" in r]
    all_runs = records + reverse
    return dict(tested=len(records), byStatus=dict(Counter(r["status"] for r in records)),
                reverse=dict(Counter(r["status"] for r in reverse)),
                checkedFrames=sum(r.get("steps", 0) for r in all_runs),
                unverified=sum(r["status"] not in VERIFIED for r in all_runs),
                maxStepDeg=max((r.get("maxStepDeg", 0.) for r in all_runs), default=0.),
                maxErrorCm=max((r.get("errorCm", 0.) for r in all_runs), default=0.),
                maxErrorRad=max((r.get("errorRad", 0.) for r in all_runs), default=0.),
                maxReturnCm=max((r.get("peakReturnCm", 0.) for r in all_runs), default=0.),
                maxReturnRad=max((r.get("peakReturnRad", 0.) for r in all_runs), default=0.))


def summarize(records):
    assemblies = defaultdict(list)
    for record in records:
        assemblies[record["id"]].append(record)
    groups = list(assemblies.values())
    stats = dict(tested=len(groups),
                 allPassed=sum(all(r["status"] == "passed" for r in group) for group in groups),
                 somePassed=sum(any(r["status"] == "passed" for r in group) for group in groups),
                 anyDirection=sum(any(r["status"] == "passed" or
                                      r.get("reverse", {}).get("status") == "passed" for r in group)
                                  for group in groups))
    return dict(all=totals(records), assemblies=stats,
                primary=totals([r for r in records if r["primary"]]),
                loop=totals([r for r in records if r["isLoop"]]),
                pinSlot=totals([r for r in records if r["isPinSlot"]]),
                endpoints={k: totals([r for r in records if r.get("endpoint") == k])
                           for k in ("bound", "probe", "guard")})


def inventory(bench, samples):
    summary = json.loads((bench / "summary.json").read_bytes())
    ids = [case["id"] for case in summary["cases"]]
    if len(ids) != len(set(ids)) or len(ids) != summary["counts"]["active"]:
        raise ValueError("inconsistent active assembly inventory")
    if samples and set(samples) - set(ids):
        raise ValueError(f"unknown sample(s): {sorted(set(samples) - set(ids))}")
    drives, hashes, no_driver = [], {}, []
    for sample in sorted(ids):
        if samples and sample not in samples:
            continue
        path = bench / sample / "mapping.json"
        data = path.read_bytes()
        mapping = json.loads(data)
        joints = mapping["joints"]
        if mapping["id"] != sample or len({j["id"] for j in joints}) != len(joints):
            raise ValueError(f"inconsistent mapping: {sample}")
        hashes[sample] = hashlib.sha256(data).hexdigest()
        drivers = [j["id"] for j in joints if j["drivable"]
                   and j["type"] in ("revolute", "prismatic")]
        if not drivers:
            no_driver.append(sample)
        drives.extend((path, hashes[sample], i) for i in drivers)
    return drives, hashes, no_driver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", type=Path, default=DATA / "bench")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--output", type=Path, help="defaults to drives.json in --bench")
    parser.add_argument("--sample", action="append", help="assembly ID, repeatable")
    parser.add_argument("--profile", choices=PROFILES, action="append", help="repeatable, default all")
    parser.add_argument("--degrees", type=float, default=360., help="full unbounded rotation probe")
    parser.add_argument("--slide-cm", type=float, default=10., help="full unbounded slide probe")
    parser.add_argument("--timeout", type=float, default=60., help="seconds per CLI call")
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    args = parser.parse_args()
    if not args.cli.is_file() or args.workers < 1:
        parser.error("expected CLI path and positive worker count")
    if not all(math.isfinite(v) and v > 0 for v in (args.degrees, args.slide_cm, args.timeout)):
        parser.error("probe extents and timeout must be positive and finite")
    profiles = tuple(dict.fromkeys(args.profile or PROFILES))
    drives, hashes, no_driver = inventory(args.bench, args.sample)
    solver = hashlib.sha256(args.cli.read_bytes()).hexdigest()
    jobs = [(*drive, profiles, args.degrees, args.slide_cm, args.cli, args.timeout)
            for drive in drives]
    records = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for i, results in enumerate(pool.map(run_driver, jobs), 1):
            records.extend(results)
            for r in results:
                for run in (r, r.get("reverse", {})):
                    if run and run["status"] not in VERIFIED:
                        print(r["id"], r["driver"], r["profile"], run["status"],
                              run.get("detail", run.get("stopped", "")), flush=True)
            if i % 25 == 0 or i == len(jobs):
                print(f"Checked {i}/{len(jobs)} coordinates", flush=True)
    if hashlib.sha256(args.cli.read_bytes()).hexdigest() != solver:
        raise ValueError("CLI changed during sweep")
    counts = {profile: summarize([r for r in records if r["profile"] == profile])
              for profile in profiles}
    for profile in profiles:
        print(profile, json.dumps(counts[profile]["all"]))
    method = dict(profiles=profiles, geometryTolerance=GEOMETRY_TOL, driftTolerance=DRIFT_TOL,
                  shortDeg=5, shortCm=.1, longDeg=90, longCm=1,
                  unboundedProbeDeg=args.degrees, unboundedProbeCm=args.slide_cm,
                  scope="Revolute and prismatic coordinates including PinSlot carriages. "
                        "Full tests both sides to mapped bounds or finite probes only. "
                        "Zero-distance sides require rejection of a small overtravel. "
                        "Short and long reverse controls never replace original outcomes.")
    save(args.output or args.bench / "drives.json",
         dict(assemblies=len(hashes), coordinates=len(drives), noScalarDriver=no_driver,
              solverSha256=solver, mappingSha256=hashes, method=method, counts=counts, records=records))
    if not drives or any(c["all"]["unverified"] for c in counts.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
