"""Snapshot benchmark for Fusion Gallery Assembly v1.0.0, volume 04.

Run from repository root after building the release CLI, downloading the
volume and extracting its assembly.json files (or supply --sevenzip).
Writes derived mappings and results to local-data only.
"""

import argparse
import copy
import hashlib
import json
import math
import os
from collections import Counter
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

from bench_check import Checker, distance, poses
from fusion_adapter import convert, joint_type, records


ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "local-data/fusion360"
GEOMETRY_TOL = 1e-7
JUMP_DEG = 30
DRIFT_TOL = 1e-5


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                    encoding="utf-8")


def invoke(cli, model, timeout):
    payload = json.dumps(model, allow_nan=False).encode()
    start = time.perf_counter()
    result = subprocess.run([cli, "solve"], input=payload, capture_output=True, timeout=timeout)
    elapsed = (time.perf_counter() - start) * 1000
    if result.returncode not in (0, 1):
        raise ValueError(result.stderr.decode(errors="replace")[:350])
    report = json.loads(result.stdout)
    if (result.returncode == 0) != (report["outcome"] == "converged"):
        raise ValueError("outcome and exit code disagree")
    return report, elapsed


def stroke(joint):
    # Intentional short perturbation for breadth. Only test targets within
    # enabled source limits if zero falls inside the exported interval.
    lo, hi = joint["min"], joint["max"]
    if (lo is not None and lo > 0) or (hi is not None and hi < 0):
        return None
    extent = math.radians(5) if joint["type"] == "revolute" else .1
    forward = min(extent, hi) if hi is not None else extent
    back = max(-extent, lo) if lo is not None else -extent
    amount = forward if forward >= -back else back
    if abs(amount) < GEOMETRY_TOL * 10:
        return None
    return [0., amount / 2, amount, amount / 2, 0.]


def percentiles(times):
    if not times:
        return None
    return {f"p{n}": round(float(np.percentile(times, n)), 3) for n in (50, 95, 99)}


def evaluate(cli, timeout, scene, case, frames):
    model = copy.deepcopy(scene["model"])
    checker = Checker(scene)
    case["expectedDof"] = checker.mobility()
    report, elapsed = invoke(cli, model, timeout)
    case["initialMs"] = elapsed
    if report["outcome"] != "converged":
        return "initial_" + report["outcome"]
    initial = poses(report["entities"])
    position, angle, hits = checker.verify(initial)
    displacement, turn = distance(checker.start, initial)
    case.update(dof=report["diagnostics"]["dof_remaining"], initialLimits=hits,
                initialCm=max(position, displacement), initialRad=max(angle, turn))
    if max(position, displacement, angle, turn) > GEOMETRY_TOL:
        return "initial_geometry"
    case["initialChecked"] = True
    if case["dof"] != case["expectedDof"]:
        return "initial_dof"
    if any(j.get("unmappedLimits") for j in scene["joints"]):
        return "unmapped_limits"
    driver = scene["driver"]
    if driver is None:
        return "no_driver"
    joint = next(j for j in scene["joints"] if j["id"] == driver)
    targets = stroke(joint)
    if targets is None:
        return "range_unresolved"
    control = next(c["kind"] for c in model["constraints"] if c["id"] == driver)
    case.update(attempted=True, expectedDrivenDof=checker.mobility(driver))
    model["entities"] = report["entities"]
    previous = initial
    for index, target in enumerate(targets):
        control["drive"] = target
        report, elapsed = invoke(cli, model, timeout)
        frame = dict(target=target, outcome=report["outcome"], elapsedMs=elapsed,
                     dof=report["diagnostics"]["dof_remaining"])
        frames.append(frame)
        if frame["outcome"] != "converged":
            return "drive_" + frame["outcome"]
        if index == 0:
            case["drivenDof"] = frame["dof"]
            if case["drivenDof"] != case["expectedDrivenDof"]:
                return "drive_dof"
        current = poses(report["entities"])
        position, angle, hits = checker.verify(current, driver, target)
        delta, rotation = distance(previous, current)
        frame.update(errorCm=position, errorRad=angle, limits=hits,
                     stepCm=float(delta), stepDeg=math.degrees(rotation))
        if frame["stepDeg"] > JUMP_DEG:
            case["jumps"] += 1
        if max(position, angle) > GEOMETRY_TOL:
            return "drive_geometry"
        if hits:
            return "limit_exceeded"
        previous = current
        model["entities"] = report["entities"]
    drift, rotation = distance(initial, previous)
    case.update(driftCm=float(drift), driftDeg=math.degrees(rotation))
    if case["jumps"]:
        return "jump_flag"
    if max(drift, rotation) > DRIFT_TOL:
        return "return_drift"
    return "passed"


def run_case(cli, timeout, source, sample, out, kinds, all_times):
    folder = out / sample
    case = dict(id=sample, occurrences=len(source["occurrences"]), groups=None, welds=kinds["Rigid"],
                joints=sum(kinds.values()) - kinds["Rigid"], types=dict(kinds),
                subset=set(kinds) <= {"Rigid", "Revolute", "Slider"}, driver=None,
                dof=None, drivenDof=None, converted=False, initialChecked=False, attempted=False,
                driftCm=None, driftDeg=None, jumps=0, sourceIssues=None)
    frames = []
    try:
        scene = convert(sample, source)
        save(folder / "mapping.json", scene)
        case.update(converted=True, groups=len(scene["model"]["entities"]), driver=scene["driver"],
                    sourceIssues=len(scene["sourceIssues"]), references=len(scene["references"]),
                    context=len(scene["context"]), warnings=len(scene["warnings"]))
        case["status"] = evaluate(cli, timeout, scene, case, frames)
    except subprocess.TimeoutExpired:
        case.update(status="timeout", detail=f"exceeded {timeout:g} s per CLI call")
    except (KeyError, ValueError, TypeError, np.linalg.LinAlgError) as error:
        case.update(status="evaluation_error" if case["converted"] else "conversion_error",
                    detail=f"{type(error).__name__}: {error}")
    times = [frame["elapsedMs"] for frame in frames]
    case.update(timingMs=percentiles(times), frames=len(frames))
    save(folder / "result.json", dict(case=case, frames=frames))
    all_times.extend(times)
    return case


def summarize(cases, total, no_joints, rigid_only):
    return dict(total=total, noJoints=no_joints, rigidOnly=rigid_only, active=len(cases),
                subset=sum(c["subset"] for c in cases), converted=sum(c["converted"] for c in cases),
                initialChecked=sum(c["initialChecked"] for c in cases),
                dofMatched=sum(c["initialChecked"] and c["dof"] == c["expectedDof"] for c in cases),
                attempted=sum(c["attempted"] for c in cases),
                passed=sum(c["status"] == "passed" for c in cases),
                subsetPassed=sum(c["subset"] and c["status"] == "passed" for c in cases),
                sourceIssues=sum(bool(c["sourceIssues"]) for c in cases),
                byStatus=dict(Counter(c["status"] for c in cases)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, default=DATA / "audit/models")
    parser.add_argument("--out", type=Path, default=DATA / "bench")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--timeout", type=float, default=15.)
    parser.add_argument("--sevenzip", help="extract assembly.json files from the downloaded archive")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    cli = shutil.which(str(args.cli))
    if not cli:
        parser.error(f"CLI not found: {args.cli}")
    if args.sevenzip:
        subprocess.run([args.sevenzip, "x", str(DATA / "gallery/a1.0.0_04.7z"),
                        f"-o{args.models}", "-aos", "-r", "assembly.json", "-bd"], check=True)
    paths = sorted(args.models.glob("*/assembly.json"))
    if not paths:
        parser.error("no assembly.json files, use --sevenzip to extract the downloaded archive")
    cases, times = [], []
    no_joints = rigid_only = 0
    for path in paths:
        source = json.loads(path.read_bytes())
        kinds = Counter(joint_type(j) for j in records(source))
        if not kinds:
            no_joints += 1
        elif set(kinds) == {"Rigid"}:
            rigid_only += 1
        else:
            case = run_case(cli, args.timeout, source, path.parent.name, args.out, kinds, times)
            cases.append(case)
            print(case["id"], case["status"], flush=True)
    counts = summarize(cases, len(paths), no_joints, rigid_only)
    summary = dict(counts=counts, cases=cases, timingMs=percentiles(times), frames=len(times),
                   solverSha256=hashlib.sha256(Path(cli).read_bytes()).hexdigest(),
                   method=dict(timing="CLI wall time per completed drive call, including process startup",
                               geometryTolerance=GEOMETRY_TOL, jumpThresholdDeg=JUMP_DEG,
                               driftTolerance=DRIFT_TOL, timeoutSeconds=args.timeout,
                               units="cm, rad unless indicated",
                               scope="Snapshot-relative five-frame single-joint probes, not CAD replay. "
                                     "DOF compares local velocity ranks at the rest pose. "
                                     "Source discrepancies and assumed grounds are counted separately."))
    save(args.out / "summary.json", summary)
    print(json.dumps(counts))


if __name__ == "__main__":
    main()
