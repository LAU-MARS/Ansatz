"""Replay the frozen 35 Fusion cycle drives without changing their direction.

Grade each accepted substep from world geometry. A stop needs an independent
witness and remains distinct from reaching all five original targets.
"""

import argparse
from collections import Counter
from copy import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, JUMP_DEG, ROOT, save, stroke
from bench_check import Checker, distance, poses
from bench_incremental import check_members, cycle_drivers
from slide_reach import proof as slider_proof
from loop_reach import cylindrical_branch, cylindrical_loops, sweep_violation

REPETITIONS = 20


def tracking_input(scene):
    if any(j.get("unmappedLimits") for j in scene["joints"]):
        raise ValueError("unmapped source travel limits")
    limits = [dict(joint_id=j["id"], min=j["min"], max=j["max"])
              for j in scene["joints"] if not j["internal"]
              and j["type"] in ("revolute", "prismatic")
              and (j["min"] is not None or j["max"] is not None)]
    limits.extend(dict(joint_id=j["id"], coordinate=axis, min=bound["min"], max=bound["max"])
                  for j in scene["joints"] if not j["internal"]
                  for axis, bound in sorted(j.get("coordinateLimits", {}).items()))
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


class PathChecker(Checker):
    """Lift revolute phases from poses and measure mobility at each accepted step."""

    def __init__(self, scene):
        super().__init__(scene)
        self.driver = scene["driver"]
        self.cylinder_angles = {}
        self.rccr = {loop[0]: (loop, cylindrical_branch(loop, self.start, self.start, self.rep)[0])
                     for loop in cylindrical_loops(scene, self.driver)}
        self.phase = {}
        self.rotations = []
        for i, (j, a, b, axis, point) in enumerate(self.joints):
            if j["type"] == "revolute":
                self.phase[j["id"]] = 0.
                ref = np.eye(3)[np.argmin(np.abs(axis))]
                ref -= axis * (axis @ ref)
                self.rotations.append((j, a, b, ref, np.cross(axis, ref)))
                # The base checker uses principal angles for bounds. Enforce
                # them below using continuous angles, including at +/-pi.
                self.joints[i] = (dict(j, min=None, max=None), a, b, axis, point)

        # A free leaf can satisfy the joint for any parent velocity. Eliminate
        # such leaves analytically before computing a per-frame SVD on cycles
        # and paths between fixed bodies. Isolated free bodies add six DOF.
        self.core = set(self.start)
        incident = {i: set() for i in self.core}
        for i, (_, a, b, _, _) in enumerate(self.joints):
            incident[a].add(i)
            incident[b].add(i)
        freedoms = dict(revolute=1, prismatic=1, cylindrical=2, spherical=3, mate=3)
        self.tree_dof = 0
        pending = list(self.core - self.fixed)
        while pending:
            leaf = pending.pop()
            if leaf not in self.core or len(incident[leaf]) > 1:
                continue
            self.core.remove(leaf)
            if not incident[leaf]:
                self.tree_dof += 6
                continue
            i = incident[leaf].pop()
            j, a, b, _, _ = self.joints[i]
            if j["id"] != self.driver:
                self.tree_dof += freedoms[j["type"]]
            parent = b if a == leaf else a
            incident[parent].remove(i)
            if parent not in self.fixed:
                pending.append(parent)
        self.core_joints = [element for element in self.joints
                            if element[1] in self.core and element[2] in self.core]

    def dof_at(self, current):
        if self.core == self.fixed:
            return self.tree_dof
        frame = copy(self)
        frame.start = {i: current[i] for i in self.core}
        frame.joints = []
        for j, a, b, axis, p in self.core_joints:
            # Compare velocities at the same world point, including when
            # anchors have moved apart along a sliding freedom.
            point = current[b][0] + current[b][1] @ (p - self.start[b][0])
            frame.joints.append((j, a, b, current[a][1] @ axis, point))
        return self.tree_dof + frame.mobility(self.driver)

    def step(self, current, target):
        linear, angular, hits = self.verify(current, self.driver, target, phases=self.cylinder_angles)
        for j, a, b, x, y in self.rotations:
            i = j["id"]
            v = current[a][1].T @ (current[b][1] @ x)
            angle = math.atan2(y @ v, x @ v)
            q = self.phase[i] + math.remainder(angle - self.phase[i], math.tau)
            self.phase[i] = q
            if i == self.driver:
                angular = max(angular, abs(q - target))
            if ((j["min"] is not None and q < j["min"] - GEOMETRY_TOL)
                    or (j["max"] is not None and q > j["max"] + GEOMETRY_TOL)):
                hits.append(i)
        return linear, angular, hits

    def check_phases(self, result):
        reported = {p["constraint_id"]: p["value"] for p in result["phases"]}
        if (len(reported) != len(result["phases"])
                or any(i not in reported or not math.isclose(q, reported[i], rel_tol=0.,
                                                             abs_tol=GEOMETRY_TOL)
                       for i, q in self.phase.items())):
            raise ValueError("published continuous angles disagree with geometry")

    def check_branches(self, current, branches):
        reported = [b for b in branches if b["kind"] == "rccr"]
        if (len(reported) != len(self.rccr)
                or {tuple(b["joints"]) for b in reported} != self.rccr.keys()):
            raise ValueError("unexpected or missing RCCR branch")
        for branch in reported:
            loop, original = self.rccr[tuple(branch["joints"])]
            side, margin = cylindrical_branch(loop, self.start, current, self.rep)
            if (not side or side != original or side != branch["side"]
                    or not math.isclose(margin, branch["margin"], rel_tol=0., abs_tol=GEOMETRY_TOL)):
                raise ValueError("RCCR side or margin disagrees with geometry")


def cylinder_block(cli, timeout, scene, checker, goal, result, accepted, phases, expected=None):
    """Verify a passive cylinder stop with a small, separately checked control.

    Reproduce the last accepted assembly before probing beyond it. Temporarily
    remove the reported bound and any coincident cylinder blockers one by one.
    A different configuration or a violation on a different axis is no proof.
    """
    active = result.get("coordinate")
    joint = int(str(scene["driver"]).split(".")[0])
    rotation = (active in ("rotation", "rx", "ry", "rz") if active else
                next(j for j in scene["joints"] if j["id"] == joint)["type"] == "revolute")
    delta = goal - result["applied"]
    if not delta:
        return None
    size = min(abs(delta), math.radians(.001) if rotation else .0001)
    # At a simultaneous zero-width limit a small residual can trip an additional
    # blocker. Retry once at half the distance. Both probes must meet the same
    # independent geometry, DOF, branch-locality and source-violation tests.
    for scale in (1., .5):
        probe = result["applied"] + math.copysign(size * scale, delta)
        proof = _cylinder_control(cli, timeout, scene, checker, result, accepted,
                                  phases, expected, joint, active, probe)
        if proof:
            return proof
    return None


def _cylinder_control(cli, timeout, scene, checker, result, accepted, phases, expected,
                      joint, active, probe):
    disabled = {}
    control = dict(scene, joints=[dict(j, coordinateLimits=dict(j.get("coordinateLimits", {})))
                                   for j in scene["joints"]])
    stop = result
    for _ in range(8):
        key = stop["blocking_joint"], stop.get("blocking_coordinate")
        if (stop["stopped"] != "joint_limit" or key == (joint, active) or key in disabled
                or abs(stop["applied"] - result["applied"]) > GEOMETRY_TOL):
            return None
        source = next((j for j in control["joints"] if j["id"] == key[0]), None)
        if source is None or key[1] not in source["coordinateLimits"]:
            return None
        disabled[key] = source["coordinateLimits"].pop(key[1])["limitSource"]
        paths = trace(cli, timeout, control, accepted + [probe])
        if len(paths) != len(accepted) + 1:
            return None
        stop = paths[-1]["result"]
        if stop["reached"]:
            break
    if not stop["reached"] or len(paths[-1]["frames"]) != 1 or stop["applied"] != probe:
        return None
    raw = poses(scene["rawModel"]["entities"])
    before = poses(paths[-2]["result"]["report"]["entities"]) if accepted else raw
    original = poses(result["report"]["entities"])
    report = stop["report"]
    after = poses(report["entities"])
    pose = representatives(checker, after)
    check_members(checker.start, raw, scene["welds"], after, report["stats"], before)
    if active:
        cm, rad, hits = checker.verify(pose, joint, probe, active, phases=dict(phases))
    else:
        # The control is not part of the accepted path.
        check = copy(checker)
        check.phase = dict(checker.phase)
        check.cylinder_angles = dict(phases)
        cm, rad, hits = check.step(pose, probe)
        expected = checker.dof_at(pose)
    if (report["outcome"] != "converged" or report["dof_remaining"] != expected
            or max(cm, rad, *distance(original, before)) > GEOMETRY_TOL
            or distance(before, after)[1] > math.radians(10.) + GEOMETRY_TOL
            or sorted(hits) != sorted(i for i, _ in disabled)):
        return None
    evidence = []
    for (i, channel), source in disabled.items():
        value = checker.measure(pose, i, channel)
        if channel == "rotation":
            previous = phases.get(i, 0.)
            value = previous + math.remainder(value - previous, math.tau)
        q = source["snapshotValue"] + source["axisSign"] * value
        if not ((source["sourceMin"] is not None and q < source["sourceMin"] - GEOMETRY_TOL)
                or (source["sourceMax"] is not None and q > source["sourceMax"] + GEOMETRY_TOL)):
            return None
        evidence.append(dict(joint=i, coordinate=channel, projected=q))
    return dict(kind="passive_cylinder", joint=result["blocking_joint"],
                coordinate=result["blocking_coordinate"], violations=evidence, probe=probe)


def verify_block(cli, timeout, scene, checker, targets, result, previous, accepted):
    """Check a stop against source geometry, an active bound or a local control."""
    driver = scene["driver"]
    if (result["stopped"] == "locked_coordinate" and not result["steps"]
            and result["blocking_joint"] is None and result.get("axial_lock_path")):
        from axial_proof import prove
        witness = prove(scene, driver, None, targets[-1])
        if witness and abs(result["applied"] - witness["value"]) <= GEOMETRY_TOL:
            return "locked_coordinate", witness
    if result["stopped"] == "singular":
        proof = sweep_violation(scene, driver, previous, targets[-1])
        if not proof and result.get("slider_circuit"):
            proof = slider_proof(scene, driver, previous, targets[-1])
        if proof and result["steps"] == 0 and result["blocking_joint"] is None:
            return "blocked_geometry", proof
    if result["stopped"] == "joint_limit":
        if result.get("blocking_coordinate"):
            proof = cylinder_block(cli, timeout, scene, checker, targets[-1], result, accepted,
                                   dict(checker.cylinder_angles))
            return ("blocked_limit", proof) if proof else ("unverified_stop", None)
        blocker = result["blocking_joint"]
        active = next(j for j in scene["joints"] if j["id"] == driver)
        delta = targets[-1] - result["applied"]
        if blocker == driver:
            bound = active["max" if delta > 0 else "min"]
            if bound is not None and abs(result["applied"] - bound) <= GEOMETRY_TOL and delta:
                return "blocked_active", dict(joint=driver, bound=bound)
        elif blocker is not None and delta and accepted:
            # Distant targets may exceed several limits or another geometric
            # boundary. Replay exactly up to the last legal pose. Remove
            # only the reported passive bound, following at most seven more
            # simultaneous blockers. Geometry must confirm the entire set.
            size = math.radians(.001) if active["type"] == "revolute" else .0001
            probe = result["applied"] + math.copysign(min(abs(delta), size), delta)
            disabled = {blocker}
            for _ in range(8):
                control = dict(scene, joints=[dict(j, min=None, max=None) if j["id"] in disabled else j
                                              for j in scene["joints"]])
                paths = trace(cli, timeout, control, accepted + [probe])
                final = paths[-1]["result"]
                if final["reached"]:
                    break
                other = final.get("blocking_joint")
                if (final.get("stopped") != "joint_limit" or other is None or other == driver
                        or other in disabled or len(paths) != len(accepted) + 1
                        or abs(final["applied"] - result["applied"]) > GEOMETRY_TOL):
                    return "unverified_stop", None
                disabled.add(other)
            if paths[-1]["result"]["reached"] and len(paths[-1]["frames"]) == 1:
                before = poses(paths[-2]["result"]["report"]["entities"])
                after = poses(paths[-1]["result"]["report"]["entities"])
                report = paths[-1]["result"]["report"]
                original = poses(result["report"]["entities"])
                pose = representatives(checker, after)
                linear, angular, hits = checker.step(pose, probe)
                check_members(checker.start, poses(scene["rawModel"]["entities"]), scene["welds"],
                              after, report["stats"], before)
                if (report["outcome"] == "converged" and report["dof_remaining"] == checker.dof_at(pose)
                        and max(linear, angular, *distance(original, before)) <= GEOMETRY_TOL
                        and distance(before, after)[1] <= math.radians(10.) + GEOMETRY_TOL
                        and set(hits) == disabled):
                    return "blocked_limit", dict(joint=blocker, blockingJoints=sorted(disabled),
                                                 errorCm=linear, errorRad=angular,
                                                 unconstrainedTarget=probe,
                                                 phaseRad=checker.phase.get(blocker))
    return "unverified_stop", None


def evaluate(cli, timeout, scene, targets):
    driver = scene["driver"]
    checker = PathChecker(scene)
    raw = poses(scene["rawModel"]["entities"])
    previous = raw
    previous_target = 0.
    accepted = []
    paths = trace(cli, timeout, scene, targets)
    last = None
    peak_cm = peak_rad = 0.
    summary = dict(status="passed", targets=targets, frames=[], steps=0, retries=0,
                   coarseJumps=0, maxStepDeg=0., errorCm=0., errorRad=0.)
    for i, (target, path) in enumerate(zip(targets, paths)):
        r, frames = path["result"], path["frames"]
        if (r["requested"] != target or len(frames) != r["steps"]
                or not math.isfinite(r["applied"]) or not math.isfinite(r["max_rotation"])
                or r["reached"] != (r["stopped"] is None)
                or (r["reached"] and (r["applied"] != target or r["blocking_joint"] is not None))):
            raise ValueError("inconsistent target accounting")
        coarse_start = previous
        largest = 0.
        applied = previous_target
        witness = sweep_violation(scene, driver, previous_target, r["applied"])
        if witness or (abs(previous_target - r["applied"]) > GEOMETRY_TOL
                       and slider_proof(scene, driver, previous_target, r["applied"])):
            raise ValueError("jumped across an unreachable interval")
        for frame in frames:
            report, value = frame["report"], frame["applied"]
            if not min(applied, target) <= value <= max(applied, target):
                raise ValueError("nonmonotone drive")
            current = poses(report["entities"])
            weld = check_members(checker.start, raw, scene["welds"], current, report["stats"], previous)
            pose = representatives(checker, current)
            checker.check_branches(pose, frame["branches"])
            if report["outcome"] != "converged" or report["dof_remaining"] != checker.dof_at(pose):
                raise ValueError("substep outcome or DOF mismatch")
            linear, angular, hits = checker.step(pose, value)
            if max(linear, angular) > GEOMETRY_TOL or hits:
                raise ValueError(f"invalid geometry or limits {linear}, {angular}, {hits}")
            largest = max(largest, distance(previous, current)[1])
            summary["errorCm"] = max(summary["errorCm"], linear, weld["cm"])
            summary["errorRad"] = max(summary["errorRad"], angular, weld["rad"])
            previous, applied, last = current, value, report
            accepted.append(value)
        checker.check_phases(r)
        checker.check_branches(previous, r["branches"])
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
                cli, timeout, scene, checker, targets[:i + 1], r, previous_target, accepted)
            if summary["status"] == "unverified_stop" and r.get("drive_probe"):
                summary["driveProbe"] = r["drive_probe"]
            return summary
        if i and target == 0.:
            cm, rad = distance(checker.start, previous)
            expanded_cm, expanded_rad = distance(raw, previous)
            turns = max(map(abs, checker.phase.values()), default=0.)
            peak_cm = max(peak_cm, float(cm), float(expanded_cm))
            peak_rad = max(peak_rad, rad, expanded_rad, turns)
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
