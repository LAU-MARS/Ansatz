"""Replay the frozen 35 Fusion cycle drives without changing their direction.

Grade each accepted substep from world geometry. A stop needs an independent
witness and remains distinct from reaching all five original targets.
"""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, JUMP_DEG, ROOT, save, stroke
from bench_check import Checker, distance, poses
from bench_incremental import check_members, cycle_drivers, invoke
from loop_reach import planar_sweep_violation

REPETITIONS = 20


def tracking_input(scene):
    limits = [dict(joint_id=j["id"], min=j["min"], max=j["max"])
              for j in scene["joints"] if not j["internal"]
              and j["type"] in ("revolute", "prismatic")
              and (j["min"] is not None or j["max"] is not None)]
    return dict(model=scene["rawModel"], welds=scene["welds"], limits=limits)


def trace(cli, timeout, scene, targets):
    args = [cli, "track", "--trace"]
    for t in targets:
        args.extend(["--drive", f"{scene['driver']}={t:.17g}"])
    proc = subprocess.run(args, input=json.dumps(tracking_input(scene), allow_nan=False).encode(),
                          capture_output=True, timeout=timeout)
    if proc.returncode not in (0, 1):
        raise ValueError(proc.stderr.decode(errors="replace")[:350])
    paths = [json.loads(line) for line in proc.stdout.splitlines()]
    if (not paths or len(paths) > len(targets)
            or any(not p["result"]["reached"] for p in paths[:-1])
            or paths[-1]["result"]["reached"] != (proc.returncode == 0)
            or (proc.returncode == 0 and len(paths) != len(targets))):
        raise ValueError("incomplete or inconsistent trace")
    return paths


def representatives(checker, current):
    return {i: current[i] for i in checker.start}


def verify_block(cli, timeout, scene, checker, targets, result, previous):
    """Check a blocked path against the source linkage or unbounded control."""
    driver = scene["driver"]
    if result["stopped"] == "singular":
        proof = planar_sweep_violation(scene, driver, previous, targets[-1])
        if proof and result["steps"] == 0 and result["blocking_joint"] is None:
            return "blocked_geometry", proof
    if result["stopped"] == "joint_limit":
        # No travel guards in the direct comparison. A converged endpoint on
        # this branch must actually violate the reported passive bound.
        direct, _ = invoke(cli, timeout, scene, targets)
        report = direct[-1]
        blocker = result["blocking_joint"]
        if (len(direct) == len(targets) and report["outcome"] == "converged"
                and blocker is not None and blocker != driver):
            pose = representatives(checker, poses(report["entities"]))
            linear, angular, hits = checker.verify(pose, driver, targets[-1])
            if max(linear, angular) <= GEOMETRY_TOL and hits == [blocker]:
                return "blocked_limit", dict(joint=blocker, errorCm=linear, errorRad=angular,
                                             unconstrainedTarget=targets[-1])
    return "unverified_stop", None


def evaluate(cli, timeout, scene, targets):
    driver = scene["driver"]
    checker = Checker(scene)
    raw = poses(scene["rawModel"]["entities"])
    previous = raw
    previous_target = 0.
    expected = checker.mobility(driver)
    paths = trace(cli, timeout, scene, targets)
    last = None
    peak_cm = peak_rad = 0.
    summary = dict(status="passed", targets=targets, frames=[], steps=0, retries=0,
                   coarseJumps=0, maxStepDeg=0., errorCm=0., errorRad=0.)
    for i, (target, path) in enumerate(zip(targets, paths)):
        r, frames = path["result"], path["frames"]
        if (r["requested"] != target or len(frames) != r["steps"]
                or r["reached"] != (r["stopped"] is None)
                or (r["reached"] and (r["applied"] != target or r["blocking_joint"] is not None))):
            raise ValueError("inconsistent target accounting")
        coarse_start = previous
        largest = 0.
        applied = previous_target
        witness = planar_sweep_violation(scene, driver, previous_target, target)
        if r["reached"] and witness:
            raise ValueError("jumped across an unreachable interval")
        for frame in frames:
            report, value = frame["report"], frame["applied"]
            if not min(applied, target) <= value <= max(applied, target):
                raise ValueError("nonmonotone drive")
            if report["outcome"] != "converged" or report["dof_remaining"] != expected:
                raise ValueError("substep outcome or DOF mismatch")
            current = poses(report["entities"])
            weld = check_members(checker.start, raw, scene["welds"], current, report["stats"], previous)
            linear, angular, hits = checker.verify(representatives(checker, current), driver, value)
            if max(linear, angular) > GEOMETRY_TOL or hits:
                raise ValueError(f"invalid geometry or limits {linear}, {angular}, {hits}")
            largest = max(largest, distance(previous, current)[1])
            summary["errorCm"] = max(summary["errorCm"], linear, weld["cm"])
            summary["errorRad"] = max(summary["errorRad"], angular, weld["rad"])
            previous, applied, last = current, value, report
        if (last != r["report"] or abs(r["applied"] - applied) > GEOMETRY_TOL
                or abs(largest - r["max_rotation"]) > GEOMETRY_TOL):
            raise ValueError("published pose or motion disagrees with accepted trace")
        if math.degrees(largest) > min(10., JUMP_DEG) + 1e-7:
            raise ValueError("excessive substep")
        coarse = math.degrees(distance(coarse_start, previous)[1])
        summary["frames"].append(dict(target=target, applied=applied, steps=len(frames),
                                      coarseDeg=coarse, maxStepDeg=math.degrees(largest)))
        summary["coarseJumps"] += int(coarse > JUMP_DEG)
        summary["maxStepDeg"] = max(summary["maxStepDeg"], math.degrees(largest))
        summary["steps"] += len(frames)
        summary["retries"] += r["retries"]
        if not r["reached"]:
            summary["stopped"] = r["stopped"]
            summary["status"], summary["proof"] = verify_block(
                cli, timeout, scene, checker, targets[:i + 1], r, previous_target)
            return summary
        if i and target == 0.:
            cm, rad = distance(checker.start, previous)
            peak_cm, peak_rad = max(peak_cm, float(cm)), max(peak_rad, rad)
        previous_target = target
    drift, rotation = distance(checker.start, previous)
    summary.update(driftCm=float(drift), driftRad=rotation,
                   expandedDriftCm=float(distance(raw, previous)[0]))
    summary.update(peakReturnCm=peak_cm, peakReturnRad=peak_rad)
    if max(peak_cm, peak_rad, drift, rotation) > DRIFT_TOL:
        summary["status"] = "return_drift"
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", type=Path, default=DATA / "bench")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--timeout", type=float, default=60.)
    args = parser.parse_args()
    if not args.cli.is_file() or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected CLI path and positive finite timeout")
    frozen = json.loads(Path(__file__).with_name("loop_cases.json").read_bytes())
    if len(frozen) != 35 or len({(c["id"], c["driver"]) for c in frozen}) != len(frozen):
        parser.error("expected the 35 distinct cycle drives from 14601cf")
    scenes = {s: json.loads((args.bench / s / "mapping.json").read_bytes())
              for s in sorted({c["id"] for c in frozen})}
    if [(k, j["id"]) for k, s in scenes.items() for j in cycle_drivers(s)] != [
            (c["id"], c["driver"]) for c in frozen]:
        parser.error("mapped cycle drives differ from the frozen set")
    cases = []
    repeated = []
    for item in frozen:
        driver = item["driver"]
        scene = dict(scenes[item["id"]], driver=driver)
        case = dict(id=item["id"], driver=driver, baseline=item["status"])
        expected = ("blocked_limit" if item["status"] == "limit_exceeded" else
                    "blocked_geometry" if item["status"] == "drive_not_converged" or item.get("sweep")
                    else "passed")
        targets = [math.radians(t) for t in (0., 2.5, 5., 2.5, 0.)]
        try:
            if stroke(next(j for j in scene["joints"] if j["id"] == driver)) != targets:
                raise ValueError("target sequence differs from 14601cf")
            case.update(evaluate(args.cli, args.timeout, scene, targets))
            if expected.startswith("blocked") or case["status"].startswith("blocked"):
                case["reverse"] = evaluate(args.cli, args.timeout, scene, [-t for t in targets])
        except (ValueError, KeyError, TypeError, subprocess.TimeoutExpired) as error:
            case.update(status="evaluation_error", detail=str(error))
        case["expected"] = expected
        case["verified"] = (case["status"] == expected and (expected == "passed"
                            or case.get("reverse", {}).get("status") == "passed"))
        if expected == "blocked_limit" and case["verified"]:
            case["verified"] = case["proof"]["joint"] == 24 and case["frames"][-1]["steps"] == 0
        if item["status"] != "passed" or item.get("sweep"):
            # A fresh, uninterrupted session per regression. Check the maximum
            # error at every zero crossing, not just the very last pose.
            sign = 1 if expected == "passed" else -1
            run = dict(id=item["id"], driver=driver, sign=sign, cycles=REPETITIONS)
            try:
                path = [0.] + [sign*t for t in targets[1:]] * REPETITIONS
                result = evaluate(args.cli, args.timeout, scene, path)
                run.update({k: v for k, v in result.items() if k not in ("frames", "targets")})
            except (ValueError, KeyError, TypeError, subprocess.TimeoutExpired) as error:
                run.update(status="evaluation_error", detail=str(error))
            repeated.append(run)
        cases.append(case)
        print(case["id"], driver, case["status"], case.get("reverse", {}).get("status", ""),
              case.get("detail", ""), flush=True)
    reverse = [c["reverse"] for c in cases if "reverse" in c]
    counts = dict(drives=len(cases), baselinePassed=sum(c["baseline"] == "passed" for c in cases),
                  byStatus=dict(Counter(c["status"] for c in cases)),
                  reversePassed=sum(c["status"] == "passed" for c in reverse),
                  reverseAttempted=len(reverse), verified=sum(c["verified"] for c in cases),
                  checkedFrames=sum(c.get("steps", 0) for c in cases + reverse),
                  repeatedPassed=sum(c["status"] == "passed" for c in repeated),
                  repeatedDrives=len(repeated), repetitions=REPETITIONS,
                  repeatedFrames=sum(c.get("steps", 0) for c in repeated),
                  coarseJumps=sum(c.get("coarseJumps", 0) for c in cases),
                  maxStepDeg=max(c.get("maxStepDeg", 0.) for c in cases + reverse))
    save(args.bench / "tracked.json", dict(
        counts=counts, cases=cases, repeated=repeated,
        solverSha256=hashlib.sha256(args.cli.read_bytes()).hexdigest(),
        method=dict(baseline="14601cf", geometryTolerance=GEOMETRY_TOL, driftTolerance=DRIFT_TOL,
                    jumpThresholdDeg=JUMP_DEG, acceptedRotationCapDeg=10,
                    scope="Frozen five-target strokes. Stops require independent evidence. "
                          "Reverse controls use a fresh session and never replace primary results.")))
    print(json.dumps(counts))
    if counts["verified"] != len(cases) or counts["repeatedPassed"] != len(repeated):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
