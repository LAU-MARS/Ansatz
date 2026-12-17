"""Replay the December 2026 Fusion direction census against a candidate CLI.

Use --suite cycles for the 15 original uninterrupted 20-round-trip regressions,
drift for the 994 single-stroke return failures, all for 24,984 directions.
The original source placements, travel, signs and grades come from the local
full-audit snapshot. Controls with removed limits are never eligible. Each run
writes cases.jsonl and summary.json into a new directory. Exit 1 means at least
one open result or regression. --list only checks and lists the selection.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from functools import lru_cache
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import time

if __name__ in ("__main__", "__mp_main__"):
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[variable] = "1"

import numpy as np

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, ROOT, save
from bench_check import Checker, angular_coordinate
from bench_coordinates import evaluate as evaluate_named
from bench_drives import targets_for
from bench_tracking import REPETITIONS, evaluate

MANIFEST_SHA256 = "3e06e65d18a6b581847ed863f96603e4aa3b19ca0d459c7d6095f526a6ffc4e8"
REBUILT_SHA256 = "a08c6a82234c46ae3f0ebd09352d5cccbab485181bbdc4b28791098a0348b31c"
PROFILES = ("short", "long")
VERIFIED = {"passed", "blocked_active", "blocked_limit", "blocked_geometry",
            "locked_coordinate", "negligible"}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def checked(path, expected):
    raw = path.read_bytes()
    if sha(raw) != expected:
        raise ValueError(f"frozen input changed: {path}")
    return raw


def manifest_hash(folder):
    digest = sha((folder / "manifest.json").read_bytes())
    if digest not in (MANIFEST_SHA256, REBUILT_SHA256):
        raise ValueError(f"frozen manifest changed: {folder}")
    return digest


def key(row):
    return row["id"], row["driver"], row["coordinate"] or "", row["sign"], row["profile"]


def driver(row):
    return str(row["driver"]) + ("." + row["coordinate"] if row["coordinate"] else "")


def census(folder, suite):
    manifest = json.loads(checked(folder / "manifest.json", manifest_hash(folder)))

    def digest(name):
        return manifest["hashes"]["local-data/fusion360/full-audit/" + name]

    def load(name):
        return checked(folder / name, digest(name))

    rows = {}
    for profile in PROFILES:
        file = io.StringIO(load(f"{profile}-directions.csv").decode("utf-8-sig"), newline="")
        for v in csv.DictReader(file):
            if v["control"]:
                continue
            r = dict(id=v["id"], volume=v["volume"], driver=int(v["driver"]),
                     coordinate=v["coordinate"] or None, profile=profile, sign=int(v["sign"]),
                     target=float(v["target"]), endpoint=v["endpoint"], topology=v["topology"],
                     baseline=v["grade"], cycles=1, type=v["type"],
                     mappingSha256=digest(f"maps/{v['id']}.json"))
            if (key(r) in rows or v["profile"] != profile or r["sign"] not in (-1, 1)
                    or not math.isfinite(r["target"]) or r["sign"] * r["target"] <= 0):
                raise ValueError(f"invalid direction {key(r)}")
            rows[key(r)] = r
    axes = {(i, d, c) for i, d, c, _, _ in rows}
    if (len(axes) != 6246 or len({k[0] for k in axes}) != 1101
            or set(rows) != {(*a, s, p) for a in axes for s in (-1, 1) for p in PROFILES}):
        raise ValueError("incomplete direction census")
    failures = [r for r in rows.values() if r["baseline"] == "return_drift"]
    if Counter(r["profile"] for r in failures) != {"short": 477, "long": 517}:
        raise ValueError("changed return drift population")
    if suite == "cycles":
        repeated = []
        for c in json.loads(load("drift/sweep.json"))["rows"]:
            joint, _, channel = str(c["driver"]).partition(".")
            target = max(c["path"], key=abs)
            r = rows[c["id"], int(joint), channel, 1 if target > 0 else -1, "short"]
            if r not in failures or stroke(r) != c["path"]:
                raise ValueError(f"changed default regression {key(r)}")
            repeated.append(dict(r, cycles=REPETITIONS))
        if len(repeated) != 15 or len({v["id"] for v in repeated}) != 15:
            raise ValueError("incomplete cycle suite")
        return repeated
    return failures if suite == "drift" else list(rows.values())


def stroke(row):
    t = row["target"]
    if row["endpoint"] == "guard":
        if row["cycles"] != 1:
            raise ValueError("zero-travel probes cannot be repeated")
        return [0., t]
    if row["coordinate"]:
        return [t, 0.] * row["cycles"]
    return [0.] + [t / 2, t, t / 2, 0.] * row["cycles"]


@lru_cache(maxsize=4)
def mapping(path, digest):
    scene = json.loads(checked(path, digest))
    if path.stem != scene["id"]:
        raise ValueError("wrong assembly in frozen mapping")
    return scene


def validate_stroke(row, scene):
    j, = [j for j in scene["joints"] if j["id"] == row["driver"]]
    sign, profile = row["sign"], row["profile"]
    if row["coordinate"]:
        angle, travel = (5., .1) if profile == "short" else (90., 1.)
        t = math.radians(angle) if angular_coordinate(row["coordinate"]) else travel
        valid = (row["coordinate"] in j["coordinates"] and row["endpoint"] == "probe"
                 and row["target"] == sign * t)
    else:
        targets, endpoint = targets_for(j, profile, sign, 360., 10.)
        if not targets:
            targets, endpoint = targets_for(j, "full", sign, 360., 10.)
        valid = (j["drivable"] and row["endpoint"] == endpoint
                 and targets == stroke(dict(row, cycles=1)))
    if not valid or j["type"] != row["type"]:
        raise ValueError(f"stroke disagrees with mapping {key(row)}")


def run(row, folder, cli, timeout):
    scene = mapping(folder / "maps" / (row["id"] + ".json"), row["mappingSha256"])
    validate_stroke(row, scene)
    start = time.perf_counter()
    try:
        if row["coordinate"]:
            c = Checker(scene)
            d, axis = row["driver"], row["coordinate"]
            result = evaluate_named(cli, timeout, scene, d, axis, row["target"], c,
                                    c.mobility(d, axis), repetitions=row["cycles"])
        else:
            result = evaluate(cli, timeout, dict(scene, driver=row["driver"]), stroke(row))
            result["applied"] = result.pop("frames")[-1]["applied"]
            del result["targets"]
        if (row["endpoint"] == "guard") != (result["status"] == "blocked_active"):
            raise ValueError("limit response differs from zero-travel probe")
        if result["status"] == "passed" and abs(row["target"]) < GEOMETRY_TOL:
            result["status"] = "negligible"
        json.dumps(result, allow_nan=False)
    except subprocess.TimeoutExpired:
        result = dict(status="timeout")
    except (ValueError, KeyError, TypeError, OSError, ArithmeticError, np.linalg.LinAlgError) as exc:
        status = ("dof_mismatch" if str(exc) in {"substep outcome or mobility mismatch",
                  "substep outcome or DOF mismatch"} else "evaluation_error")
        result = dict(status=status, detail=str(exc)[:500])
    return dict(row, **result, ms=round((time.perf_counter() - start) * 1000., 2))


def totals(rows):
    changes = Counter((r["baseline"], r["status"]) for r in rows)
    return dict(tested=len(rows), assemblies=len({r["id"] for r in rows}),
                byStatus=Counter(r["status"] for r in rows),
                unverified=sum(r["status"] not in VERIFIED for r in rows),
                regressions=sum(a in VERIFIED and a != b for a, b in changes.elements()),
                driftResolved=sum(r["baseline"] == "return_drift" and r["status"] == "passed" for r in rows),
                transitions={f"{a}->{b}": count for (a, b), count in sorted(changes.items())},
                maxReturnCm=max((r.get("peakReturnCm", 0.) for r in rows), default=0.),
                maxReturnRad=max((r.get("peakReturnRad", 0.) for r in rows), default=0.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("drift", "cycles", "all"), default="drift")
    parser.add_argument("--audit", type=Path, default=DATA / "full-audit")
    parser.add_argument("--out", type=Path, help="new result directory")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--profile", choices=PROFILES)
    parser.add_argument("--sample", action="append", help="exact assembly ID, repeatable")
    parser.add_argument("--driver", help="joint or joint.coordinate, e.g. 11.rotation")
    parser.add_argument("--sign", type=int, choices=(-1, 1))
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument("--timeout", type=float, default=35., help="seconds per subprocess")
    parser.add_argument("--list", action="store_true", help="print selected probes without running the CLI")
    args = parser.parse_args()
    if args.workers < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected positive worker count and finite positive timeout")
    probes = [r for r in census(args.audit, args.suite)
              if (not args.profile or r["profile"] == args.profile)
              and (not args.sample or r["id"] in args.sample)
              and (not args.driver or driver(r) == args.driver)
              and (not args.sign or r["sign"] == args.sign)]
    if not probes or set(args.sample or []) - {r["id"] for r in probes}:
        parser.error("empty selection or missing sample(s)")
    if args.list:
        for row in probes:
            print(row["id"], driver(row), row["profile"], row["sign"], row["target"], row["baseline"])
        return
    cli = args.cli.resolve()
    solver = sha(cli.read_bytes())
    out = args.out or DATA / "reliability" / (time.strftime("%Y%m%d-%H%M%S-") + args.suite)
    out.mkdir(parents=True, exist_ok=False)
    print(f"Output {out}, {len(probes)} probes, CLI {solver}", flush=True)
    start = time.perf_counter()
    rows = []
    with (out / "cases.jsonl").open("x", encoding="utf-8") as f, ProcessPoolExecutor(args.workers) as pool:
        tasks = [pool.submit(run, r, args.audit, cli, args.timeout) for r in probes]
        for n, task in enumerate(as_completed(tasks), 1):
            result = task.result()
            print(json.dumps(result, allow_nan=False, ensure_ascii=False), file=f, flush=True)
            rows.append(result)
            if n % min(100, max(1, len(probes) // 10)) == 0 or n == len(probes):
                print(f"{n}/{len(probes)}, {time.perf_counter() - start:.1f}s",
                      dict(Counter(r["status"] for r in rows)), flush=True)
    if sha(cli.read_bytes()) != solver or set(map(key, rows)) != set(map(key, probes)):
        raise ValueError("CLI changed or missing direction")
    summary = dict(suite=args.suite, solverSha256=solver, manifestSha256=manifest_hash(args.audit),
                   timeoutSeconds=args.timeout, workers=args.workers, geometryTolerance=GEOMETRY_TOL,
                   driftTolerance=DRIFT_TOL, elapsedSeconds=round(time.perf_counter() - start, 2),
                   byProfile={p: totals([r for r in rows if r["profile"] == p]) for p in PROFILES},
                   counts=totals(rows))
    save(out / "summary.json", summary)
    print(json.dumps(summary["counts"]))
    if (summary["counts"]["unverified"] or summary["counts"]["regressions"]
            or args.suite != "all" and summary["counts"]["driftResolved"] < len(rows)):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
