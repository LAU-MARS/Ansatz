"""Frozen scalar-limit snapshot repair gate for the full Fusion census.

Use --suite hits for the 89 original 1 mm failures, --suite bounded for all
262 bounded assemblies, or --suite all to add the ten invalid start controls.
No drive command, auxiliary equality or modified travel is sent to the solver.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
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

from bench import DATA, GEOMETRY_TOL, ROOT, save
from bench_check import Checker, distance, poses
from bench_incremental import check_members
from bench_reliability import checked, manifest_hash, mapping, sha
from bench_tracking import representatives, tracking_input

SHIFT_CM = (.03, -.04, math.sqrt(.0075))


def population(folder, suite):
    manifest = json.loads(checked(folder / "manifest.json", manifest_hash(folder)))

    def digest(name):
        return manifest["hashes"]["local-data/fusion360/full-audit/" + name]

    limits = json.loads(checked(folder / "limits.json", digest("limits.json")))
    bounded = {x["id"]: x for x in limits if x["bounded"]}
    rows = []
    for line in checked(folder / "static.jsonl", digest("static.jsonl")).splitlines():
        a = json.loads(line)
        if a["group"] != "active" or "repair" not in a or a["unsupported"]:
            continue
        sample = a["id"]
        initial = a["snapshot"]["hits"]
        if sample not in bounded and not initial:
            continue
        hit = a["repair"]["hits"]
        if initial:
            if sample in bounded:
                raise ValueError("initial violation leaked into repair cohort")
            label = "invalid_start"
        else:
            baseline = bounded[sample]
            if (baseline["hit"] != hit or baseline["original"] != a["expected"]
                    or baseline["repaired"] != a["expected"] or (baseline["code"] == 2) != bool(hit)):
                raise ValueError("inconsistent snapshot baseline")
            label = "outside_after_solve" if hit else "inside_after_solve"
        rows.append(dict(id=sample, volume=a["volume"], mappingSha256=digest(f"maps/{sample}.json"),
                         baseline=label, baselineHits=initial or hit, expectedDof=a["expected"],
                         group=a["displaced"], before=a["before"], bounded=bounded.get(sample, {}).get("bounded")))
    if (len({r["id"] for r in rows}) != 272 or len(bounded) != 262
            or sum(len(v["hit"]) for v in bounded.values()) != 97
            or Counter(r["baseline"] for r in rows) != dict(outside_after_solve=89,
                                                           inside_after_solve=173, invalid_start=10)):
        raise ValueError("changed repair census")
    if suite == "hits":
        return [r for r in rows if r["baseline"] == "outside_after_solve"]
    if suite == "bounded":
        return [r for r in rows if r["baseline"] != "invalid_start"]
    return rows


def perturb(model, check, group):
    """Displace every member of the same highest-degree free rigid group."""
    degrees = Counter(i for _, a, b, _, _ in check.joints for i in (a, b) if i not in check.fixed)
    if group != min(degrees, key=lambda i: (-degrees[i], i)):
        raise ValueError("wrong displaced rigid group")
    changed = deepcopy(model)
    for ent in changed["entities"]:
        if check.rep.get(ent["id"], ent["id"]) == group:
            t = ent["geometry"]["pose"]["translation"]
            for axis, value in zip("xyz", SHIFT_CM):
                t[axis] += value
    return changed


def local_dof(check, current, *, include_locks=False):
    """Rebuild physical rows at the returned pose. One-sided bounds never lock."""
    frame = copy(check)
    frame.start = current
    frame.joints = []
    for j, a, b, direction, p in check.joints:
        # Sliding endpoints can separate. Evaluate the instantaneous velocity at B's pivot.
        anchor = current[b][0] + current[b][1] @ (p - check.start[b][0])
        axis = current[a][1] @ direction
        frame.joints.append((j, a, b, axis, anchor))
        if include_locks and j["min"] is not None and j["min"] == j["max"]:
            # A coincident slider and hinge together remove the last local
            # freedom. Add the complementary rows before measuring rank so a
            # dependent lock does not automatically count as one fewer DOF.
            other = {"prismatic": "revolute", "revolute": "prismatic"}[j["type"]]
            frame.joints.append((dict(j, type=other), a, b, axis, anchor))
    return frame.mobility()


def verify(scene, check, raw, result, expected, clean):
    if (result["outcome"] != "converged" or result.get("coordinates")
            or not 0. <= result["max_residual"] <= GEOMETRY_TOL):
        raise ValueError("snapshot did not converge cleanly")
    current = poses(result["entities"])
    weld = check_members(check.start, raw, scene["welds"], current, result["stats"])
    pose = representatives(check, current)
    cm, rad, hits = check.verify(pose)
    if max(cm, rad) > GEOMETRY_TOL or hits:
        raise ValueError(f"geometry or limits failed {cm}, {rad}, {hits}")
    shift, turn = distance(raw, current)
    if clean and max(shift, turn) > GEOMETRY_TOL:
        raise ValueError("valid initial placement moved")
    joints = {v["constraint_id"]: v for v in result["joints"]}
    if len(joints) != len(result["joints"]):
        raise ValueError("duplicate joint report")
    for j, _, _, _, _ in check.joints:
        if j["min"] is None and j["max"] is None:
            continue
        axis = "slide" if j["type"] == "prismatic" else "rotation"
        actual = check.measure(pose, j["id"], axis)
        reported = joints[j["id"]]
        if reported["joint_kind"] != j["type"] or not abs(reported["value"] - actual) <= GEOMETRY_TOL:
            raise ValueError("limit coordinate disagrees with world pose")
    dof = local_dof(check, pose)
    if result["dof_remaining"] != dof or dof != expected:
        raise ValueError(f"equality DOF changed: {result['dof_remaining']}, independent {dof}, source {expected}")
    locked = None
    if any(j["min"] is not None and j["min"] == j["max"] for j, *_ in check.joints):
        locked = local_dof(check, pose, include_locks=True)
    if result.get("dof_with_locks") != locked:
        raise ValueError("zero-width travel DOF mismatch")
    return dict(errorCm=max(float(cm), weld["cm"]), errorRad=max(rad, weld["rad"]), dof=dof,
                dofWithLocks=locked, shiftCm=float(shift), turnRad=turn, iterations=result["stats"]["iterations"])


def snapshot(cli, payload, timeout, reject=False):
    proc = subprocess.run([cli, "track", "--snapshot"], input=json.dumps(payload, allow_nan=False).encode(),
                          capture_output=True, timeout=timeout)
    if reject:
        if proc.returncode != 2 or proc.stdout:
            raise ValueError("out-of-range, otherwise valid start was accepted or silently rebased")
        error = json.loads(proc.stderr)
        if error["kind"] != "invalid_model" or "outside joint travel" not in error["message"]:
            raise ValueError("unexpected refusal for out-of-range start")
        return error
    if proc.returncode:
        raise ValueError((proc.stderr or proc.stdout).decode(errors="replace")[:400])
    return json.loads(proc.stdout)


def run(job):
    row, folder, cli, timeout = job
    scene = mapping(folder / "maps" / (row["id"] + ".json"), row["mappingSha256"])
    check = Checker(scene)
    raw = poses(scene["rawModel"]["entities"])
    payload = tracking_input(scene)
    reject = row["baseline"] == "invalid_start"
    frozen = [dict(joint_id=j["id"], min=j["min"], max=j["max"]) for j in scene["joints"]
              if not j["internal"] and (j["min"] is not None or j["max"] is not None)]
    if (not frozen or payload["limits"] != frozen or check.mobility() != row["expectedDof"]
            or check.verify(check.start)[2] != (row["baselineHits"] if reject else [])
            or not reject and [v["joint_id"] for v in frozen] != row["bounded"]):
        raise ValueError(f"limits, pose, or DOF differ from frozen mapping {row['id']}")
    if not reject:
        dirty = dict(payload, model=perturb(payload["model"], check, row["group"]))
        before = check.verify(representatives(check, poses(dirty["model"]["entities"])))[:2]
        if max(before) <= GEOMETRY_TOL or max(abs(x-y) for x, y in zip(before, row["before"])) > 1e-10:
            raise ValueError("snapshot perturbation differs from baseline")
    result = dict(row)
    try:
        first = snapshot(cli, payload, timeout, reject)
        if reject:
            result.update(status="rejected_invalid_start", reason=first["message"])
        else:
            result["clean"] = verify(scene, check, raw, first, row["expectedDof"], True)
            restored = snapshot(cli, dirty, timeout)
            result["repaired"] = verify(scene, check, raw, restored, row["expectedDof"], False)
            result.update(status="passed")
    except subprocess.TimeoutExpired:
        result.update(status="timeout")
    except (ValueError, KeyError, TypeError, ArithmeticError, OSError, np.linalg.LinAlgError) as exc:
        result.update(status="failed", detail=str(exc)[:450])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("hits", "bounded", "all"), default="all")
    parser.add_argument("--audit", type=Path, default=DATA / "full-audit")
    parser.add_argument("--out", type=Path, help="new result directory")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--sample", action="append", help="exact assembly ID, repeatable")
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument("--timeout", type=float, default=35.)
    args = parser.parse_args()
    if args.workers < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected positive workers and finite positive timeout")
    rows = [r for r in population(args.audit, args.suite) if not args.sample or r["id"] in args.sample]
    if not rows or set(args.sample or []) - {r["id"] for r in rows}:
        parser.error("empty selection or missing sample(s)")
    cli = args.cli.resolve()
    solver = sha(cli.read_bytes())
    out = args.out or DATA / "reliability" / time.strftime("%Y%m%d-%H%M%S-limits")
    out.mkdir(parents=True, exist_ok=False)
    print(f"Output {out}, CLI {solver}", flush=True)
    cases = []
    with ProcessPoolExecutor(args.workers) as pool:
        for n, case in enumerate(pool.map(run, [(r, args.audit, cli, args.timeout) for r in rows]), 1):
            cases.append(case)
            if n % 50 == 0 or n == len(rows):
                print(f"{n}/{len(rows)}", dict(Counter(x["status"] for x in cases)), flush=True)
    if sha(cli.read_bytes()) != solver:
        raise ValueError("CLI changed during the repair sweep")
    counts = {k: Counter(x["status"] for x in cases if x["baseline"] == k)
              for k in sorted({r["baseline"] for r in rows})}
    save(out / "summary.json", dict(suite=args.suite, solverSha256=solver, manifestSha256=manifest_hash(args.audit),
                                    shiftCm=SHIFT_CM, geometryTolerance=GEOMETRY_TOL,
                                    timeoutSeconds=args.timeout, counts=counts, cases=cases))
    print(json.dumps(counts))
    if any(x["status"] not in ("passed", "rejected_invalid_start") for x in cases):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
