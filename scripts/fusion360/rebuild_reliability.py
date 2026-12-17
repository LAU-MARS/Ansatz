"""Rebuild the frozen replay inputs from extracted Gallery volumes, without a CLI.

The repository carries grades and digest commitments only. Never overwrite an
existing audit. Reject incompatible adapters and incomplete / altered sources.
See reliability/README.md for the grade encoding.
"""

import argparse
from collections import Counter, defaultdict
import csv
import io
import json
import math
import os
from pathlib import Path

if __name__ == "__main__":
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[variable] = "1"

from bench import DATA
from bench_check import Checker, angular_coordinate, poses
from bench_drives import targets_for
from bench_limit_repair import perturb
from bench_reliability import PROFILES, REBUILT_SHA256, sha, stroke
from bench_tracking import representatives
from fusion_adapter import convert

GRADES = Path(__file__).with_name("reliability") / "grades.tsv"
GRADE_SHA256 = "40f8932cdc83b438ce1874fe44d64ca00f9849f6b5f08dd88267dc4abbbf08bc"
SOURCES_SHA256 = "405c944696bc355f5d07bf8bb20cf4efab60079a11e8be8b27572959a3fd4143"
LABELS = {".": "passed", "a": "blocked_active", "g": "blocked_geometry", "l": "blocked_limit",
          "k": "locked_coordinate", "n": "negligible", "d": "return_drift",
          "s": "unverified_stop", "t": "timeout", "r": "dof_mismatch"}
FIELDS = ("volume", "id", "profile", "control", "driver", "type", "coordinate", "sign",
          "target", "endpoint", "topology", "grade")


def grades():
    data = GRADES.read_bytes().replace(b"\r\n", b"\n")
    if sha(data) != GRADE_SHA256:
        raise ValueError("changed direction labels")
    return list(csv.DictReader(io.StringIO(data.decode("ascii")), delimiter="\t"))


def topology(check, driver):
    """Detect alternate paths including parallel edges and paths between anchors."""
    for contract, label in ((False, "loop"), (True, "anchored")):
        graph = defaultdict(list)
        for j, a, b, _, _ in check.joints:
            if contract:
                a = -1 if a in check.fixed else a
                b = -1 if b in check.fixed else b
            if j["id"] == driver:
                start, end = a, b
            else:
                graph[a].append(b)
                graph[b].append(a)
        stack, seen = [start], {start}
        while stack:
            for node in graph[stack.pop()]:
                if node not in seen:
                    stack.append(node)
                    seen.add(node)
        if end in seen:
            return label
    return "bridge"


def directions(row, scene, check):
    """Map each grade to a unique signed target using the frozen sort order."""
    result = []
    for j in sorted(scene["joints"], key=lambda item: item["id"]):
        axes = [None] if j["drivable"] else sorted(j["coordinates"])
        if not axes:
            continue
        kind = topology(check, j["id"])
        for axis in axes:
            for profile in PROFILES:
                for sign in (-1, 1):
                    if axis:
                        angle, slide = (5., .1) if profile == "short" else (90., 1.)
                        target = sign * (math.radians(angle) if angular_coordinate(axis) else slide)
                        source = "probe"
                    else:
                        path, source = targets_for(j, profile, sign, 360., 10.)
                        if not path:
                            path, source = targets_for(j, "full", sign, 360., 10.)
                        target = max(path, key=abs)
                    result.append(dict(id=row["id"], volume=row["volume"], profile=profile,
                                       control="", driver=j["id"], type=j["type"], coordinate=axis,
                                       sign=sign, target=target, endpoint=source, topology=kind))
    if len(row["grades"]) != len(result):
        raise ValueError(f"coordinate count changed: {row['id']}")
    for r, grade in zip(result, row["grades"]):
        r["grade"] = LABELS[grade]
    return result


def limit_input(row, scene, check):
    bounded = [j["id"] for j in scene["joints"] if not j["internal"]
               and (j["min"] is not None or j["max"] is not None)]
    tag = row["limits"]
    rejected = tag.startswith("!")
    if (tag == "-") != (not bounded) or rejected != (row["grades"] == "-"):
        raise ValueError(f"changed limit population: {row['id']}")
    if not bounded:
        return None, None
    hits = [] if tag in ("clean", "stopped") else [int(i) for i in tag.lstrip("!").split(",")]
    if not set(hits).issubset(bounded) or (hits if rejected else []) != check.verify(check.start)[2]:
        raise ValueError(f"changed original limit evidence: {row['id']}")
    degrees = Counter(i for _, a, b, _, _ in check.joints for i in (a, b) if i not in check.fixed)
    group = min(degrees, key=lambda i: (-degrees[i], i))
    dirty = perturb(scene["rawModel"], check, group)
    before = check.verify(representatives(check, poses(dirty["entities"])))[:2]
    dof = check.mobility()
    static = dict(id=row["id"], volume=row["volume"], group="active", unsupported=0,
                  expected=dof, before=before, displaced=group, snapshot=dict(hits=hits if rejected else []),
                  repair=dict(hits=[] if rejected else hits))
    if rejected:
        return static, None
    limits = dict(id=row["id"], hit=hits, original=dof, repaired=dof, bounded=bounded,
                  code=2 if hits else 1 if tag == "stopped" else 0)
    return static, limits


def encode(value):
    return json.dumps(value, allow_nan=False).encode("ascii")


def build(volumes, out):
    tables = {p: io.StringIO(newline="") for p in PROFILES}
    csvs = {p: csv.DictWriter(t, fieldnames=FIELDS, lineterminator="\n") for p, t in tables.items()}
    for writer in csvs.values():
        writer.writeheader()
    hashes, sources, repeated, snapshots, controls = {}, [], [], [], []

    def write(name, data):
        (out / name).write_bytes(data)
        hashes["local-data/fusion360/full-audit/" + name] = sha(data)

    (out / "maps").mkdir()
    (out / "drift").mkdir()
    for row in grades():
        k, n = row["id"], row["volume"]
        raw = (volumes / n / k / "assembly.json").read_bytes()
        sources.append(f"{n}/{k} {sha(raw)}")
        scene = convert(k, json.loads(raw))
        if any(j.get("unmappedLimits") for j in scene["joints"]):
            raise ValueError(f"unmapped travel on {k}")
        write(f"maps/{k}.json", encode(scene))
        check = Checker(scene)
        if row["grades"] != "-":
            probes = directions(row, scene, check)
            for r in probes:
                csvs[r["profile"]].writerow(r)
            if row["cycle"] != "-":
                r = probes[int(row["cycle"])]
                name = r["driver"] if not r["coordinate"] else f"{r['driver']}.{r['coordinate']}"
                repeated.append(dict(id=k, driver=name, path=stroke(dict(r, cycles=1))))
        snapshot, limit = limit_input(row, scene, check)
        if snapshot:
            snapshots.append(encode(snapshot))
        if limit:
            controls.append(limit)
    if sha("\n".join(sources).encode()) != SOURCES_SHA256:
        raise ValueError("source assembly metadata differs from the frozen volumes")
    for p, table in tables.items():
        write(f"{p}-directions.csv", table.getvalue().encode("ascii"))
    write("drift/sweep.json", encode(dict(rows=repeated)))
    write("static.jsonl", b"\n".join(snapshots) + b"\n")
    write("limits.json", encode(controls))
    return encode(dict(sourceSha256=SOURCES_SHA256, gradesSha256=GRADE_SHA256, hashes=hashes))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--volumes", type=Path, default=DATA / "volumes")
    parser.add_argument("--out", type=Path, default=DATA / "reliability-baseline")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    manifest = build(args.volumes, args.out)
    print(f"Manifest {sha(manifest)}", flush=True)
    if sha(manifest) != REBUILT_SHA256:
        raise ValueError("mapping or direction drift in rebuilt audit inputs")
    (args.out / "manifest.json").write_bytes(manifest)


if __name__ == "__main__":
    main()
