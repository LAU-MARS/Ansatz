"""Gate the original Fusion Assembly 04 population, without shipping Gallery data."""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, ROOT, save
from bench_drives import inventory, targets_for
from bench_check import angular_coordinate

# Sorted assembly/joint[.coordinate] keys, not a hash of computed poses.
POPULATION = "0eaf98cc548f4f6b8983439437f6ff37a407734ca34f3d92a30353a17bc29775"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(keys):
    return hashlib.sha256("\n".join(sorted(keys)).encode()).hexdigest()


def validate_run(row, run, joint, sign, named):
    profile = row["profile"]
    label = (row["id"], row["driver"], profile, sign)
    if named:
        angle, slide = (5., .1) if profile == "short" else (360., 10.)
        channel = row["coordinate"]
        extent = math.radians(angle) if angular_coordinate(channel) else slide
        require(channel in joint["coordinates"] and row["target"] == sign * extent,
                f"wrong coordinate target {label}")
    else:
        targets, endpoint = targets_for(joint, profile, sign, 360., 10.)
        require(run["targets"] == targets and run["endpoint"] == endpoint, f"wrong stroke {label}")
        require(all(0 <= run[k] <= GEOMETRY_TOL for k in ("errorRad", "errorCm")),
                f"geometry outside tolerance {label}")
    status = run["status"]
    if status == "passed":
        metrics = ("drift",) if named else ("peakReturnCm", "peakReturnRad")
        require(run["steps"] >= 2 and 0 <= run["maxStepDeg"] <= 10. + 1e-7,
                f"empty or discontinuous motion {label}")
        require(all(0 <= run[k] <= DRIFT_TOL for k in metrics), f"return drift {label}")
        if named:
            require(0 <= run["maxError"] <= GEOMETRY_TOL, f"geometry outside tolerance {label}")
        return
    proof = run.get("proof") or {}
    if named:
        kind = {"locked_coordinate": ("locked_coordinate", "invariant"),
                "blocked_geometry": ("singular", "triangle")}.get(status)
        require(kind and (run["reason"], proof.get("kind")) == kind and run["steps"] == 0
                and run["applied"] == 0., f"unverified coordinate stop {label}")
    elif status == "blocked_active":
        require(endpoint == "guard" and run["stopped"] == "joint_limit"
                and proof == dict(joint=joint["id"], bound=0.), f"unverified active bound {label}")
    elif status == "blocked_limit":
        require(run["stopped"] == "joint_limit" and proof.get("joint") == 24
                and row["id"] == "56433_67c97ec6", f"unexpected passive limit {label}")
    else:
        require(status == "blocked_geometry" and run["stopped"] == "singular"
                and proof.get("gap", 0.) > 0., f"unverified geometry stop {label}")


def audit(bench, cli):
    scalar, mappings, _ = inventory(bench, None)
    solver = hashlib.sha256(cli.read_bytes()).hexdigest()

    def load(name):
        data = json.loads((bench / f"{name}.json").read_bytes())
        require(data["solverSha256"] == solver, f"stale solver in {name}")
        return data

    initial = load("summary")["counts"]
    require([initial[k] for k in ("total", "active", "initialChecked", "dofMatched")]
            == [751, 100, 100, 100], "unexpected volume or missing initial poses")
    inc = load("incremental")
    require(len(inc["cases"]) == 100 and {c["id"] for c in inc["cases"]} == mappings.keys()
            and all(c["attempted"] and c["initialChecked"] for c in inc["cases"]),
            "every active assembly must have an incremental drive")
    tracked = load("tracked")["counts"]
    require(tracked["verified"] == tracked["drives"] == 35
            and tracked["reversePassed"] == tracked["reverseAttempted"] == 8
            and tracked["repeatedPassed"] == tracked["repeatedDrives"] == 14
            and tracked["repetitions"] == 20, "loop regression")
    joints = {}
    for case in inc["cases"]:
        key = case["id"]
        scene = json.loads((bench / key / "mapping.json").read_bytes())
        joints.update({(key, j["id"]): j for j in scene["joints"]})
        default = (scene["driver"], None) if scene["driver"] is not None else (
            scene["coordinateDriver"]["id"], scene["coordinateDriver"]["coordinate"])
        require((case["driver"], case.get("coordinate")) == default and len(case["frames"]) == 5,
                f"missing or different default drive {key}")
        if key == "56433_67c97ec6":
            require(case["status"] == "limit_exceeded" and case["driver"] == 1
                    and [f["limits"] for f in case["frames"]] == [[], [24], [24], [24], []],
                    "unexpected direct pedal limit result")
        else:
            require(case["status"] == "passed", f"incremental regression {key}")
    drives, named = load("drives"), load("coordinates")
    for source in (drives, named):
        require(source["mappingSha256"] == mappings, "mapping changed since evaluation")
        m = source["method"]
        require(m["geometryTolerance"] == GEOMETRY_TOL and m["driftTolerance"] == DRIFT_TOL
                and m["unboundedProbeDeg"] == 360 and m["unboundedProbeCm"] == 10
                and m["shortDeg"] == 5 and m["shortCm"] == .1, "different regression envelope")
    require(drives["method"]["longDeg"] == 90 and drives["method"]["longCm"] == 1,
            "wrong long stroke")
    scalar_keys = {f"{path.parent.name}/{joint}" for path, _, joint in scalar}
    named_keys = {f"{r['id']}/{r['driver']}.{r['coordinate']}" for r in named["records"]}
    require(len(scalar_keys) == 500 and len(named_keys) == 167
            and digest(scalar_keys | named_keys) == POPULATION, "changed joint population")
    reached = set()
    verified = Counter()
    outcomes = []
    for source, keys, profiles in [(drives, scalar_keys, ("short", "long", "full")),
                                   (named, named_keys, ("short", "full"))]:
        seen = set()
        for row in source["records"]:
            key = f"{row['id']}/{row['driver']}"
            if source is named:
                key += "." + row["coordinate"]
            profile = row["profile"]
            both = profile == "full" or source is named
            direction = (1 if row["target"] > 0 else -1) if source is named else row["sign"]
            item = (key, profile, direction if both else 0)
            require(key in keys and profile in profiles and direction in (-1, 1) and item not in seen,
                    f"unexpected or duplicate probe {item}")
            seen.add(item)
            runs = [row]
            if not both and row["status"] != "passed":
                runs.append(row["reverse"])
            for index, run in enumerate(runs):
                status = run["status"]
                validate_run(row, run, joints[row["id"], row["driver"]],
                             -direction if index else direction, source is named)
                if status == "passed" and profile == "short":
                    reached.add(row["id"])
                verified[status] += 1
                outcomes.append(f"{key}/{profile}/{direction}/{index}/{status}")
        expected = sum(2 if p == "full" or source is named else 1 for p in profiles)
        require(len(seen) == expected * len(keys), "missing probe")
    require(reached == mappings.keys(), f"missing reversible motion {sorted(mappings.keys()-reached)}")
    fingerprint = digest(outcomes)
    baseline = Path(__file__).with_name("p0.sha256").read_text(encoding="ascii").strip()
    require(fingerprint == baseline, f"per-drive outcomes changed, review regression {fingerprint}")
    return dict(assemblies=len(reached), scalar=len(scalar_keys), named=len(named_keys),
                verified=dict(verified), solverSha256=solver, outcomeSha256=fingerprint)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", type=Path, default=DATA / "bench")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    args = parser.parse_args()
    evidence = audit(args.bench, args.cli)
    save(args.bench / "p0.json", evidence)
    print(json.dumps(evidence))


if __name__ == "__main__":
    main()
