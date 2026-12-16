"""Audit the compiled spatial session against independently measured geometry.

Runs only dimensioned reference assemblies. No Gallery data, browser, or
precomputed motion is needed. Run after building the release CLI.
"""

import argparse
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from bench import DRIFT_TOL, GEOMETRY_TOL, save
from bench_check import Checker, angle, distance, poses, rotation
from spatial_cases import OUTPUT, ROOT, narrow_gap, scenes


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sides(scene):
    return itertools.product((-1, 1), repeat=len(scene["pivots"]) // 3)


class Loop:
    """Solve a scalar length closure independently in output angle space.

    E and F are the two ends of a connecting rod. For a spherical four-bar
    they are unit tips of two hinge axes and the rod length is their chord.
    Both cases constrain F to a circle. At fixed input the squared length
    error is a sinusoid of the *output* angle. Three samples determine it.
    """

    def __init__(self, scene, first):
        pivots = scene["pivots"]
        a, e, f, b = [pivots[i-1] for i in (1, first, first+1, first+2)]
        self.ids = [a["id"], e["id"], f["id"], b["id"]]
        self.input = e["a"]
        self.rod = e["b"]
        self.output = f["b"]
        self.a = np.array(a["axis"])
        self.b = np.array(b["axis"])
        if e["axis"] is None:
            self.kind = "rssr"
            self.p, self.e, self.f, self.q = (np.array(j["point"]) for j in (a, e, f, b))
        else:
            self.kind = "spherical_4r"
            self.p, self.q = np.zeros(3), np.zeros(3)
            self.e, self.f = np.array(e["axis"]), np.array(f["axis"])
        self.q += self.b * (self.b @ (self.f-self.q))
        self.length2 = float((self.f-self.e) @ (self.f-self.e))
        self.x = self.f - self.q
        self.y = np.cross(self.b, self.x)

    def endpoint(self, t):
        return self.p + rotation(t*self.a) @ (self.e-self.p)

    def coefficients(self, t):
        e = self.endpoint(t)

        def residual(v):
            d = self.q + v - e
            return float(d @ d) - self.length2

        left, up, right = residual(self.x), residual(self.y), residual(-self.x)
        offset = (left + right) / 2.
        return offset, left - offset, up - offset

    def clearance(self, t):
        z, c, s = self.coefficients(t)
        return math.hypot(c, s) - abs(z)

    def boundary(self, witness=math.pi/2, target=math.pi):
        """Locate the first boundary between a legal seed and a known gap."""
        lo, hi = 0., witness
        require(self.clearance(lo) > 0 and self.clearance(hi) < 0 and self.clearance(target) > 0,
                "missing interior infeasibility witness")
        for _ in range(48):
            mid = (lo + hi) / 2
            if self.clearance(mid) > 0:
                lo = mid
            else:
                hi = mid
        return lo

    def state(self, e, f):
        if self.kind == "rssr":
            n = np.cross(self.b, e-self.q)
            triple = n @ (f-self.q)
            norm = np.linalg.norm(n) * np.linalg.norm(f-self.q)
        else:
            triple = np.cross(e, self.b) @ f
            norm = np.linalg.norm(np.cross(e, f)) * np.linalg.norm(np.cross(self.b, f))
        require(norm > 1e-12 and abs(triple) > 1e-12, "unresolved assembly side")
        return int(np.sign(triple)), float(abs(triple) / norm)

    def roots(self, t):
        z, c, s = self.coefficients(t)
        mag = math.hypot(c, s)
        if abs(z) >= mag:
            return {}
        mid = math.atan2(s, c)
        delta = math.acos(-z / mag)
        e = self.endpoint(t)
        modes = {}
        for u in (mid-delta, mid+delta):
            f = self.q + self.x*math.cos(u) + self.y*math.sin(u)
            modes[self.state(e, f)[0]] = f
        require(len(modes) == 2, "output modes not distinct")
        return modes

    def tips(self, current):
        def map_tip(body, tip):
            p, r = current[body]
            return r @ tip + p if self.kind == "rssr" else r @ tip

        return map_tip(self.input, self.e), map_tip(self.output, self.f)

    def verify(self, t, current, side, reported):
        e, f = self.tips(current)
        measured, margin = self.state(e, f)
        require(reported["joints"] == self.ids and reported["kind"] == self.kind,
                "wrong loop identity")
        require(measured == side == reported["side"], "branch changed or misreported")
        require(abs(margin-reported["margin"]) <= GEOMETRY_TOL, "incorrect margin")
        roots = self.roots(t)
        require(side in roots, "reached a geometrically impossible pose")
        error = float(max(np.linalg.norm(e-self.endpoint(t)), np.linalg.norm(f-roots[side])))
        require(error <= GEOMETRY_TOL, f"pin discrepancy {error}")
        return margin, error


def verify_geometry(scene, current, applied):
    """Check both anchors, all oriented axes and the drive from body poses."""
    require(set(current) == {e["id"] for e in scene["input"]["model"]["entities"]}, "wrong body set")
    base_p, base_r = current[1]
    cm, rad = float(np.linalg.norm(base_p)), angle(base_r)
    principal = {}
    for j in scene["pivots"]:
        ta, ra = current[j["a"]]
        tb, rb = current[j["b"]]
        p = np.array(j["point"])
        cm = max(cm, float(np.linalg.norm((ta+ra@p)-(tb+rb@p))))
        if j["axis"] is None:
            continue
        n = np.array(j["axis"])
        u, v = ra@n, rb@n
        rad = max(rad, math.atan2(np.linalg.norm(np.cross(u, v)), u@v))
        ref = np.cross(n, np.eye(3)[np.argmin(np.abs(n))])
        x, y = ra@ref, rb@ref
        principal[j["id"]] = math.atan2(u @ np.cross(x, y), x@y)
    rad = max(rad, abs(math.remainder(principal[scene["drive"]] - applied, math.tau)))
    require(max(cm, rad) <= GEOMETRY_TOL, f"geometric violation {cm} cm, {rad} rad")
    return cm, rad, principal


def mobility(scene, report, current, drive=None):
    """Compute the instantaneous rank again from world pins at this pose."""
    joints = []
    for j in scene["pivots"]:
        p, r = current[j["a"]]
        # A ball has no axis. Checker's angular block is zero in this case.
        axis = r @ j["axis"] if j["axis"] is not None else np.zeros(3)
        joints.append(dict(id=j["id"], a=j["a"], b=j["b"], origin=p+r@j["point"], axis=axis,
                           type="revolute" if j["axis"] is not None else "spherical"))
    world = dict(model=report, occurrences={i: dict(id=i, group=i) for i in current},
                 grounded=[1], references=[], context=[], joints=joints)
    return Checker(world).mobility(drive)


def verify_return(loops, initial, current):
    # Two spherical joints leave a genuine spin DOF along the connector.
    # Audit both endpoint positions; report its full SO(3) change separately.
    rods = {loop.rod for loop in loops if loop.kind == "rssr"}
    cm, rad = distance({i: p for i, p in initial.items() if i not in rods}, current)
    roll = 0.
    for loop in loops:
        if loop.rod in rods:
            t0, r0 = initial[loop.rod]
            t1, r1 = current[loop.rod]
            roll = max(roll, angle(r0 @ r1.T))
            for tip in (loop.e, loop.f):
                cm = max(cm, np.linalg.norm((t0+r0@tip)-(t1+r1@tip)))
    require(max(cm, rad) <= DRIFT_TOL, f"return drift {cm} cm, {rad} rad")
    return float(cm), rad, roll


def invoke(cli, timeout, scene, mode, targets, blocked):
    args = [cli, "track", "--trace", "--branches=" + ",".join(map(str, mode))]
    for t in targets:
        args.extend(["--drive", f"{scene['drive']}={t:.17g}"])
    run = subprocess.run(args, input=json.dumps(scene["input"], allow_nan=False).encode(),
                         capture_output=True, timeout=timeout)
    require(run.returncode == int(blocked), f"CLI exit {run.returncode} {run.stderr[:300]}")
    paths = [json.loads(line) for line in run.stdout.splitlines()]
    require(len(paths) == len(targets), "incomplete CLI trace")
    return paths


def evaluate(cli, timeout, scene, mode, repetitions=1):
    loops = [Loop(scene, first) for first in range(2, len(scene["pivots"]), 3)]
    expected_dof = sum(loop.kind == "rssr" for loop in loops)
    lo, hi = map(math.radians, scene["safe"])
    blocked = hi < math.pi
    targets = [0.] + [hi, 0., lo, 0.] * repetitions
    case = dict(key=scene["key"], sides=list(mode), drivenDof=expected_dof, frames=0, retries=0,
                minMargin=1., maxStepDeg=0., maxAnchorCm=0., maxAxisRad=0., maxTipError=0.,
                maxReturnCm=0., maxReturnRad=0., maxRodRotationRad=0.)
    if "challenge" in scene:
        witness = math.radians(scene["witness"])
        target = math.radians(scene["challenge"])
        case["boundaryDeg"] = math.degrees(loops[0].boundary(witness, target))
        targets.append(target)
    elif blocked:
        # Same final drive modulo 360°. Negative path is clear; positive
        # interval contains a witness of geometric impossibility at +90°.
        case["boundaryDeg"] = math.degrees(loops[0].boundary())
        targets.extend([-math.pi, 0., math.pi])
    paths = invoke(cli, timeout, scene, mode, targets, blocked)
    start = previous = last = None
    prev_target = 0.
    continuous = {}
    for i, (target, path) in enumerate(zip(targets, paths)):
        r, frames = path["result"], path["frames"]
        stop = blocked and i == len(targets)-1
        require(r["requested"] == target and r["reached"] == (not stop), "unexpected reach state")
        require(len(frames) == r["steps"] and bool(frames) != stop, "wrong substep count")
        require(r["stopped"] == ("singular" if stop else None), "unexpected stop reason")
        require(r["blocking_joint"] is None, "unexpected limit")
        require(abs(r["applied"]-(prev_target if stop else target)) <= GEOMETRY_TOL,
                "incorrect applied target")
        case["retries"] += r["retries"]
        largest = 0.
        for frame in frames:
            t, report = frame["applied"], frame["report"]
            require(min(prev_target, target) <= t <= max(prev_target, target), "nonmonotone drive")
            require(report["outcome"] == "converged" and report["dof_remaining"] == expected_dof,
                    "wrong outcome or driven mobility")
            current = poses(report["entities"])
            cm, rad, measured = verify_geometry(scene, current, t)
            require(mobility(scene, report, current, scene["drive"]) == expected_dof, "rank mismatch")
            if start is None:
                case["freeDof"] = mobility(scene, report, current)
                require(case["freeDof"] == expected_dof+1, "drive does not remove one DOF")
            joints = {j["constraint_id"]: j["value"] for j in report["joints"]}
            require(measured.keys() == joints.keys() and len(joints) == len(report["joints"])
                    and all(abs(math.remainder(v-joints[i], math.tau)) <= GEOMETRY_TOL
                            for i, v in measured.items()), "wrong measured joint state")
            case["maxAnchorCm"] = max(case["maxAnchorCm"], cm)
            case["maxAxisRad"] = max(case["maxAxisRad"], rad)
            for loop, side, branch in zip(loops, mode, frame["branches"], strict=True):
                margin, err = loop.verify(t, current, side, branch)
                case["minMargin"] = min(case["minMargin"], margin)
                case["maxTipError"] = max(case["maxTipError"], err)
            if previous is not None:
                largest = max(largest, distance(previous, current)[1])
                for joint, v in measured.items():
                    delta = math.remainder(v-continuous[joint], math.tau)
                    require(abs(delta) <= math.radians(10)+GEOMETRY_TOL, "joint phase jumped")
                    continuous[joint] += delta
            else:
                start = current
                continuous = measured
            if t == 0. and i:
                dc, dr, roll = verify_return(loops, start, current)
                case["maxReturnCm"] = max(case["maxReturnCm"], dc)
                case["maxReturnRad"] = max(case["maxReturnRad"], dr)
                case["maxRodRotationRad"] = max(case["maxRodRotationRad"], roll)
            previous, last, prev_target = current, frame, t
            case["frames"] += 1
        require(last["report"] == r["report"] and abs(prev_target-r["applied"]) <= GEOMETRY_TOL,
                "published frame changed")
        for loop, side, branch in zip(loops, mode, r["branches"], strict=True):
            loop.verify(r["applied"], previous, side, branch)
        require(largest <= math.radians(10)+GEOMETRY_TOL and abs(largest-r["max_rotation"]) <= GEOMETRY_TOL,
                "body step too large or misreported")
        case["maxStepDeg"] = max(case["maxStepDeg"], math.degrees(largest))
        phases = {p["constraint_id"]: p["value"] for p in r["phases"]}
        require(phases.keys() == continuous.keys() and len(phases) == len(r["phases"]), "phase IDs")
        if i == 0:
            # At ±pi the standard principal-angle convention admits either
            # representation. Keep the chosen turn count fixed thereafter.
            for joint, v in phases.items():
                require(abs(math.remainder(v-continuous[joint], math.tau)) <= GEOMETRY_TOL,
                        "initial phase disagrees with measured pose")
                continuous[joint] = v
        require(all(abs(phases[j]-v) <= GEOMETRY_TOL for j, v in continuous.items()),
                "continuous phase disagrees with measured travel")
        require(abs(phases[scene["drive"]]-r["applied"]) <= GEOMETRY_TOL, "drive lost full turn")
    require((case["minMargin"] > 0 and case["frames"] > 1), "empty or singular path")
    case["targetsDeg"] = [math.degrees(t) for t in targets]
    case["stopVerified"] = blocked
    return case, np.concatenate([loop.tips(start)[1] for loop in loops])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--repeat-turns", type=int, metavar="N",
                        help="run only the full-turn Cardan and dual rigs, N cycles per mode")
    parser.add_argument("--timeout", type=float, default=60.)
    args = parser.parse_args()
    if not args.cli.is_file() or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("expected CLI path and positive finite timeout")
    if args.repeat_turns is not None and not 1 <= args.repeat_turns <= 100:
        parser.error("expected between 1 and 100 full-turn cycles")
    if args.repeat_turns:
        selected = [s for s in scenes() if s["key"] in ("cardan", "dual")]
        scope = f"Cardan and dual RSSR, {args.repeat_turns} cycles of 0, +360, 0, -360, 0 degrees."
        output = OUTPUT / "turns.json"
    else:
        selected = scenes() + scenes(holdout=True) + [narrow_gap()]
        scope = "Four reference designs, four transformed variants and one narrow-gap control."
        output = OUTPUT / "report.json"
    cases = []
    for scene in selected:
        observed = []
        for mode in sides(scene):
            try:
                case, seed = evaluate(args.cli, args.timeout, scene, mode, args.repeat_turns or 1)
                require(all(np.linalg.norm(seed-x) > GEOMETRY_TOL for x in observed), "duplicate pose")
                observed.append(seed)
                case["passed"] = True
            except (ValueError, KeyError, TypeError, subprocess.TimeoutExpired) as e:
                case = dict(key=scene["key"], sides=list(mode), passed=False, error=str(e))
            cases.append(case)
            print(scene["key"], mode, case.get("error", "passed"), flush=True)
    counts = dict(assemblies=len({c["key"] for c in cases}), modes=len(cases),
                  passed=sum(c["passed"] for c in cases), frames=sum(c.get("frames", 0) for c in cases),
                  stops=sum(c.get("stopVerified", False) for c in cases))
    save(args.output or output, dict(counts=counts, cases=cases,
                           solverSha256=hashlib.sha256(args.cli.read_bytes()).hexdigest(),
                           method=dict(geometryTolerance=GEOMETRY_TOL, driftTolerance=DRIFT_TOL,
                                       scope=f"{scope} "
                                             "RSSR return checks use ball positions, with free rod "
                                             "rotation reported separately. Tip errors use cm for "
                                             "RSSR and unit-vector distance for spherical linkages.")))
    print(json.dumps(counts))
    if counts["passed"] != counts["modes"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
