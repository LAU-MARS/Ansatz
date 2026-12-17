"""Check compiled 3D sessions on all mappings produced by bench.py.

One timed process per five-target session. A separate undriven snapshot
process checks compile-time pose and mobility and is excluded from timings.
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import time
from collections import Counter

import numpy as np

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, JUMP_DEG, ROOT, percentiles, save, stroke
from bench_check import angular_coordinate, Checker, angle, distance, poses


def invoke(cli, timeout, scene, targets):
    args = [cli, "incremental"]
    key = str(scene["driver"])
    if scene.get("channel"):
        key += "." + scene["channel"]
    for value in targets:
        args.extend(["--drive", f"{key}={value:.17g}"])
    payload = json.dumps(dict(model=scene["rawModel"], welds=scene["welds"]), allow_nan=False).encode()
    start = time.perf_counter()
    proc = subprocess.run(args, input=payload, capture_output=True, timeout=timeout)
    elapsed = 1000 * (time.perf_counter() - start)
    if proc.returncode not in (0, 1):
        raise ValueError(proc.stderr.decode(errors="replace")[:350])
    reports = [json.loads(line) for line in proc.stdout.splitlines()]
    if not reports or (proc.returncode == 0) != (reports[-1]["outcome"] == "converged"):
        raise ValueError("exit code and outcome disagree")
    if not proc.returncode and len(reports) != max(1, len(targets)):
        raise ValueError("incomplete incremental session")
    return reports, elapsed


def check_members(merged, initial, welds, current, stats, previous=None):
    """Check the expanded world poses, not just the group representatives."""
    if set(current) != set(initial):
        raise ValueError("unexpected or missing raw entities")
    if len(merged) != stats["rigid_groups"]:
        raise ValueError("wrong rigid group count")
    if stats["solved_components"] + stats["reused_components"] != stats["components"]:
        raise ValueError("inconsistent cache counts")
    if len(set(stats["affected_components"])) != stats["solved_components"]:
        raise ValueError("inconsistent affected components")
    changed = set(stats["affected_entities"])
    if not changed.issubset(current):
        raise ValueError("invalid affected body")
    if previous:
        for i in set(current) - changed:
            if not all(np.array_equal(m, n) for m, n in zip(current[i], previous[i])):
                raise ValueError(f"untouched entity {i} moved")
    cm = rad = 0.
    for a, b in welds:
        ta, ra = current[a]
        tb, rb = current[b]
        cm = max(cm, np.linalg.norm((tb - ta) - ra @ (initial[b][0] - initial[a][0])))
        rad = max(rad, angle(rb @ ra.T))
    if max(cm, rad) > GEOMETRY_TOL:
        raise ValueError(f"weld expansion error {cm} cm, {rad} rad")
    return dict(cm=float(cm), rad=float(rad))


def evaluate(cli, timeout, scene, case):
    checker = Checker(scene)
    raw = poses(scene["rawModel"]["entities"])
    (snapshot,), elapsed = invoke(cli, timeout, scene, [])
    case["initialMs"] = elapsed
    if snapshot["outcome"] != "converged":
        return "initial_" + snapshot["outcome"]
    initial = poses(snapshot["entities"])
    stats = snapshot["stats"]
    case.update(groups=stats["rigid_groups"], components=stats["components"],
                trees=stats["tree_components"], dof=snapshot["dof_remaining"],
                expectedDof=checker.mobility())
    case["initialWeldError"] = check_members(checker.start, raw, scene["welds"], initial, stats)
    position, turn, hits = checker.verify({i: initial[i] for i in checker.start})
    case["initialLimits"] = hits
    if max(position, turn, *distance(raw, initial)) > GEOMETRY_TOL:
        return "initial_geometry"
    if case["dof"] != case["expectedDof"]:
        return "initial_dof"
    case["initialChecked"] = True
    if any(j.get("unmappedLimits") for j in scene["joints"]):
        return "unmapped_limits"
    driver = scene["driver"]
    channel = None
    if driver is None:
        if not scene.get("coordinateDriver"):
            return "no_driver"
        driver = scene["coordinateDriver"]["id"]
        channel = scene["coordinateDriver"]["coordinate"]
        case.update(driver=driver, coordinate=channel)
        scene = dict(scene, driver=driver, channel=channel)
        amount = math.radians(5) if angular_coordinate(channel) else .1
        targets = [0., amount / 2, amount, amount / 2, 0.]
    else:
        targets = stroke(next(j for j in scene["joints"] if j["id"] == driver))
    if targets is None:
        return "range_unresolved"
    case.update(attempted=True, expectedDrivenDof=checker.mobility(driver, channel))
    reports, elapsed = invoke(cli, timeout, scene, targets)
    case["sessionMs"] = elapsed
    previous = initial
    issues = []
    for n, (target, report) in enumerate(zip(targets, reports)):
        if report["outcome"] != "converged":
            return "drive_" + report["outcome"]
        if n == 0:
            case["drivenDof"] = report["dof_remaining"]
            if case["drivenDof"] != case["expectedDrivenDof"]:
                issues.append("drive_dof")
        stats = report["stats"]
        current = poses(report["entities"])
        weld = check_members(checker.start, raw, scene["welds"], current, stats, previous)
        position, turn, hits = checker.verify({i: current[i] for i in checker.start}, driver, target, channel)
        delta, rotation = distance(previous, current)
        frame = dict(target=target, dof=report["dof_remaining"], limits=hits, weldError=weld,
                     errorCm=position, errorRad=turn, stepCm=float(delta), stepDeg=math.degrees(rotation),
                     solved=stats["solved_components"], reused=stats["reused_components"],
                     propagated=stats["propagated_joints"], iterations=stats["iterations"],
                     affected=stats["affected_entities"])
        case["frames"].append(frame)
        if max(position, turn) > GEOMETRY_TOL:
            issues.append("drive_geometry")
        if hits:
            issues.append("limit_exceeded")
        if frame["stepDeg"] > JUMP_DEG:
            case["jumps"] += 1
        previous = current
    # Report max drift for the same group frames as the baseline. A distant
    # welded child origin can move farther, recorded separately below.
    drift, rotation = distance({i: initial[i] for i in checker.start}, previous)
    case.update(driftCm=float(drift), driftDeg=math.degrees(rotation),
                expandedDriftCm=float(distance(initial, previous)[0]))
    if issues:
        return issues[0]
    if case["jumps"]:
        return "jump_flag"
    if max(drift, rotation) > DRIFT_TOL:
        return "return_drift"
    return "passed"


def cycle_drivers(scene):
    """Drive edges with an alternate path of at least two distinct edges."""
    reps = {o["id"]: o["group"] for o in scene["occurrences"].values()}
    graph = {}
    for j in scene["joints"]:
        a, b = (reps.get(j[k], j[k]) for k in ("a", "b"))
        if a != b:
            graph.setdefault(a, set()).add(b)
            graph.setdefault(b, set()).add(a)
    for j in scene["joints"]:
        if not j["drivable"]:
            continue
        a, b = (reps.get(j[k], j[k]) for k in ("a", "b"))
        seen = {a}
        stack = list(graph[a] - {b})
        while stack:
            node = stack.pop()
            if node == b:
                yield j
                break
            if node not in seen:
                seen.add(node)
                stack.extend(graph[node] - seen)


def totals(cases):
    frames = [f for c in cases for f in c["frames"]]
    return dict(active=len(cases), initialChecked=sum(c["initialChecked"] for c in cases),
                attempted=sum(c["attempted"] for c in cases),
                passed=sum(c["status"] == "passed" for c in cases),
                subsetPassed=sum(c["subset"] and c["status"] == "passed" for c in cases),
                weldCases=sum(bool(c["welds"]) for c in cases),
                weldChecks=sum(c["welds"] * (int(c["initialChecked"]) + len(c["frames"])) for c in cases),
                frames=len(frames), withReuse=sum(any(f["reused"] for f in c["frames"]) for c in cases),
                solved=sum(f["solved"] for f in frames), reused=sum(f["reused"] for f in frames),
                treePropagations=sum(f["propagated"] for f in frames),
                byStatus=dict(Counter(c["status"] for c in cases)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", type=Path, default=DATA / "bench")
    parser.add_argument("--cycles", action="store_true",
                        help="probe each drive on a cycle in a fresh session and write loops.json")
    parser.add_argument("--timeout", type=float, default=60.)
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    args = parser.parse_args()
    cli = shutil.which(str(args.cli))
    if not cli or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected an existing CLI and a positive finite timeout")
    subprocess.run([cli, "incremental", "--help"], timeout=args.timeout, check=True, capture_output=True)
    baseline = json.loads((args.bench / "summary.json").read_bytes())
    cases = []

    def run_case(base, scene):
        case = dict(id=base["id"], driver=scene["driver"] if scene else None, subset=base["subset"],
                    welds=base["welds"], initialChecked=False, attempted=False, jumps=0, frames=[])
        if not args.cycles:
            case["baseline"] = base["status"]
        if not base["converted"]:
            case["status"] = "no_mapping"
        else:
            try:
                case["status"] = evaluate(cli, args.timeout, scene, case)
            except subprocess.TimeoutExpired:
                case.update(status="timeout", detail=f"exceeded {args.timeout:g} s per CLI call")
            except (KeyError, ValueError, TypeError, np.linalg.LinAlgError) as error:
                case.update(status="evaluation_error", detail=f"{type(error).__name__}: {error}")
        cases.append(case)
        print(case["id"], case["driver"], case["status"], flush=True)

    for base in baseline["cases"]:
        scene = None
        if base["converted"]:
            scene = json.loads((args.bench / base["id"] / "mapping.json").read_bytes())
        if not args.cycles:
            run_case(base, scene)
        elif scene:
            for j in cycle_drivers(scene):
                run_case(base, dict(scene, driver=j["id"]))
    counts = totals(cases)
    sessions = [c["sessionMs"] for c in cases if len(c["frames"]) == 5]
    name = "loops.json" if args.cycles else "incremental.json"
    scope = "Same short stroke as bench.py, falling back to one named coordinate when needed."
    if args.cycles:
        scope = "One session per candidate cycle drive, collapsed parallel edges ignored."
        counts["cycleDrives"] = counts.pop("active")
        counts["assemblies"] = len({c["id"] for c in cases})
    save(args.bench / name, dict(
        counts=counts, cases=cases, sessionMs=percentiles(sessions), sessions=len(sessions),
        solverSha256=hashlib.sha256(Path(cli).read_bytes()).hexdigest(),
        method=dict(timing="One CLI process including startup, compile and all five drive targets. "
                           "Percentiles across complete sessions. Baseline uses separate processes.",
                    timeoutSeconds=args.timeout, geometryTolerance=GEOMETRY_TOL,
                    jumpThresholdDeg=JUMP_DEG, driftTolerance=DRIFT_TOL,
                    scope=scope + " Weld poses and unaffected entity immobility checked on raw bodies.")))
    print(json.dumps(counts))


if __name__ == "__main__":
    main()
