"""One independent short motion check per active model in verified Gallery volumes.

This inventory smoke test is separate from the frozen volume 04 gate. A failed
default drive does not imply that all other drives on that assembly fail.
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
    for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[name] = "1"

import numpy as np

from bench import DATA, ROOT, save, stroke
from bench_check import Checker, angular_coordinate
from bench_coordinates import evaluate as named_motion
from bench_tracking import evaluate as scalar_motion
from fusion_adapter import convert


def probe(job):
    directory, number, sample, sha, cli, timeout = job
    row = dict(id=sample, volume=number, sourceSha256=sha)
    stage = "input"
    try:
        data = (directory / number / sample / "assembly.json").read_bytes()
        if hashlib.sha256(data).hexdigest() != sha:
            raise ValueError("metadata differs from verified inventory")
        stage = "mapping"
        scene = convert(sample, json.loads(data))
        row.update(references=len(scene["references"]), sourceIssues=len(scene["sourceIssues"]),
                   warnings=scene["warnings"])
        if any(j.get("unmappedLimits") for j in scene["joints"]):
            return dict(row, status="unmapped_limits", joints=[
                dict(id=j["id"], name=j["name"], limits=j["unmappedLimits"])
                for j in scene["joints"] if j.get("unmappedLimits")])
        outside = [j["id"] for j in scene["joints"] if not j["internal"]
                   and ((j["min"] is not None and j["min"] > 1e-9)
                        or (j["max"] is not None and j["max"] < -1e-9))]
        if outside:
            return dict(row, status="initial_limit", joints=outside)
        stage = "motion"
        if scene["driver"] is not None:
            joint = next(j for j in scene["joints"] if j["id"] == scene["driver"])
            row["driver"] = joint["id"]
            targets = stroke(joint)
            if targets is None:
                return dict(row, status="range_unresolved")
            result = scalar_motion(cli, timeout, scene, targets)
        elif scene["coordinateDriver"]:
            driver = scene["coordinateDriver"]
            axis, joint_id = driver["coordinate"], driver["id"]
            row.update(driver=joint_id, coordinate=axis)
            check = Checker(scene)
            target = math.radians(5) if angular_coordinate(axis) else .1
            result = named_motion(cli, timeout, scene, joint_id, axis, target, check,
                                  check.mobility(joint_id, axis))
        else:
            return dict(row, status="no_driver")
        row.update(result)
    except subprocess.TimeoutExpired:
        row.update(status="timeout")
    except (OSError, KeyError, IndexError, ValueError, TypeError, ArithmeticError,
            np.linalg.LinAlgError) as exc:
        row.update(status=stage + "_error", detail=str(exc)[:400])
    return row


def summarize(inventory, folder, solver):
    """Merge completed reports for the same solver and exact source archives."""
    result = {}
    by_id = {}
    review = []
    counts = Counter()
    for number, source in sorted(inventory["verified"].items()):
        path = folder / f"{number}.json"
        if not path.is_file():
            continue
        report = json.loads(path.read_bytes())
        if (report["solverSha256"] != solver or report["volume"] != number
                or report["archiveSha256"] != source["sha256"]):
            continue
        expected = {k: v["sha256"] for k, v in source["samples"].items()
                    if set(v["types"]) - {"Rigid"}}
        if (len(report["cases"]) != len(expected)
                or {r["id"]: r["sourceSha256"] for r in report["cases"]} != expected):
            raise ValueError(f"inconsistent volume {number} cases")
        result[number] = dict(Counter(row["status"] for row in report["cases"]))
        for row in report["cases"]:
            sample = row["id"]
            if sample in by_id:
                if (row["sourceSha256"], row["status"]) != by_id[sample]:
                    raise ValueError(f"conflicting duplicate {sample}")
                continue
            by_id[sample] = row["sourceSha256"], row["status"]
            counts[row["status"]] += 1
            if row["status"] != "passed":
                review.append({k: row[k] for k in ("volume", "id", "driver", "coordinate", "status",
                                                   "stopped", "reason", "proof", "joints", "detail",
                                                   "peakReturnCm", "peakReturnRad", "drift") if k in row})
    missing = sorted(set(inventory["verified"]) - result.keys())
    return dict(solverSha256=solver, active=len(by_id), counts=dict(counts), volumes=result,
                verifiedVolumes=len(inventory["verified"]), untested=missing,
                pending=inventory["pending"], failed=inventory["failed"],
                scope="One default short drive per active assembly. A stop is not a round trip.",
                exceptions=review)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--volumes", type=Path, default=DATA / "volumes")
    parser.add_argument("--output", type=Path, default=DATA / "volume-checks")
    parser.add_argument("--timeout", type=float, default=30.)
    parser.add_argument("--workers", type=int, default=4)
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("numbers", nargs="*", type=int)
    args = parser.parse_args()
    if args.workers < 1 or args.timeout <= 0 or not math.isfinite(args.timeout):
        parser.error("invalid worker count or timeout")
    inventory = json.loads((args.volumes / "inventory.json").read_bytes())
    verified = inventory["verified"]
    volumes = [f"{n:02}" for n in args.numbers] or sorted(verified)
    if len(volumes) != len(set(volumes)) or set(volumes) - verified.keys():
        parser.error("expected distinct verified volume IDs")
    solver = hashlib.sha256(args.cli.read_bytes()).hexdigest()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for number in volumes:
            source = verified[number]
            jobs = [(args.volumes, number, sample, meta["sha256"], args.cli, args.timeout)
                    for sample, meta in source["samples"].items() if set(meta["types"]) - {"Rigid"}]
            rows = list(pool.map(probe, jobs))
            if solver != hashlib.sha256(args.cli.read_bytes()).hexdigest():
                raise ValueError("CLI changed during benchmark")
            counts = dict(Counter(row["status"] for row in rows))
            save(args.output / f"{number}.json", dict(
                volume=number, archiveSha256=source["sha256"], solverSha256=solver,
                scope="One short default drive on the imported snapshot. No reverse substitution.",
                timeoutSeconds=args.timeout, active=len(rows), counts=counts, cases=rows))
            print(number, len(rows), counts, flush=True)
    summary = summarize(inventory, args.output, solver)
    save(args.output / "summary.json", summary)
    print("Total:", summary["active"], summary["counts"])


if __name__ == "__main__":
    main()
