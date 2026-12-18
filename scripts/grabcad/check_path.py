"""Independently sample STEP solids along the disassembly translations.

Read sample20/plans/NN.json. Each step translates its ids by t * offset
(mm in world coordinates), then takes the group away. The remaining parts
stay at their original poses. Only moving vs stationary pairs are sampled.
These are discrete checks, not a continuous collision certificate.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import math
import multiprocessing as mp
from pathlib import Path

import OCP
from OCP.gp import gp_Trsf, gp_Vec
from OCP.TopLoc import TopLoc_Location

from interference import SAMPLE, SMALL_MM3, check_pair, checked_parts
from plan_batch import separate_boxes
from witness import Body, find


FRACTIONS = (0.1, 0.5, 0.9)
SECTION_SAMPLES = 32


def interval(a, b, offset):
    """Clip [0, 1] to times when the translated world AABB intersects b."""
    lo, hi = 0.0, 1.0
    for k, speed in enumerate(offset):
        lower = b["min"][k] - a["max"][k]
        upper = b["max"][k] - a["min"][k]
        if speed == 0:
            if lower > 0 or upper < 0:
                return None
            continue
        start, end = sorted((lower / speed, upper / speed))
        lo, hi = max(lo, start), min(hi, end)
        if lo > hi:
            return None
    return lo, hi


def candidates(steps, parts):
    remaining = set(range(1, len(parts) + 1))
    for number, step in enumerate(steps, 1):
        ids, offset = step["ids"], step["offset"]
        if (not ids or any(type(i) is not int or i not in remaining for i in ids)
                or len(set(ids)) != len(ids)):
            raise ValueError(f"Invalid or repeated part at step {number}")
        if (len(offset) != 3 or not all(map(math.isfinite, offset))
                or not any(offset)):
            raise ValueError(f"Invalid translation at step {number}")
        remaining.difference_update(ids)
        pairs, touches = [], []
        for i in ids:
            for j in sorted(remaining):
                window = interval(parts[i-1][0], parts[j-1][0], offset)
                if window is None:
                    continue
                if window[0] == window[1]:
                    # A single instant of AABB contact has no interior.
                    touches.append(dict(a=i, b=j, t=window[0]))
                else:
                    pairs.append(dict(a=i, b=j, interval=window, frames=[]))
        yield dict(step=number, ids=ids, offset=offset, pairs=pairs, touches=touches)


def translated(solid, offset, t):
    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(*(v*t for v in offset)))
    return solid.Moved(TopLoc_Location(trsf))


def check(item, plans, output, timeout):
    code = item["id"]
    data = (plans / f"{code}.json").read_bytes()
    plan = json.loads(data)
    if plan["id"] != code or plan["sha256"] != item["sha256"]:
        raise ValueError(f"Incorrect plan ID or source SHA for {code}")
    parts, invalid = checked_parts(item)
    steps = list(candidates(plan["steps"], parts))
    stationary = {}
    counts = Counter()
    for step, planned in zip(steps, plan["steps"], strict=True):
        for pair in step["pairs"]:
            i, j = pair["a"], pair["b"]
            lo, hi = pair["interval"]
            if [i, j] in planned["supports"]:
                # Recheck against the actual STEP bounds. Nearly coplanar
                # faces can create an interval well below kernel precision.
                if not separate_boxes(parts[i-1][0], parts[j-1][0], step["offset"]):
                    raise ValueError(f"{code}: no separating support for {i}, {j}")
                t = 0.001 / math.hypot(*step["offset"])
                if not hi < t < 1:
                    raise ValueError(f"{code}: contact persists beyond departure")
                moved = translated(parts[i-1][1], step["offset"], t)
                row = check_pair(moved, parts[j-1][1], i, j, invalid, timeout)
                if row["status"] != "clear":
                    raise ValueError(f"{code}: unresolved departure for {i}, {j}")
                pair["departure"] = dict(t=t, distance_mm=0.001, **row)
            for fraction in FRACTIONS:
                t = lo + (hi - lo) * fraction
                if not lo < t < hi:
                    row = dict(status="uncertain", volume_mm3=None,
                               reason="no representable interior sample")
                else:
                    moved = translated(parts[i-1][1], step["offset"], t)
                    row = check_pair(moved, parts[j-1][1], i, j, invalid, timeout)
                    if row["status"] == "clear":
                        if j not in stationary:
                            stationary[j] = Body(j, *parts[j-1])
                        box = {k: [x + t * v for x, v in zip(parts[i-1][0][k], step["offset"])]
                               for k in ("min", "max")}
                        point = find(Body(i, box, moved), stationary[j], SECTION_SAMPLES)
                        if point:
                            row = dict(status="witness", volume_mm3=None, **point)
                pair["frames"].append(dict(t=t, **row))
                counts[row["status"]] += 1

    report = dict(id=code, sha256=item["sha256"], plan_sha256=sha256(data).hexdigest(),
                  ocp=OCP.__version__, part_count=len(parts), invalid_parts=invalid,
                  small_mm3=SMALL_MM3, fractions=FRACTIONS, section_samples=SECTION_SAMPLES,
                  step_count=len(steps),
                  candidate_pairs=sum(len(step["pairs"]) for step in steps),
                  counts=dict(sorted(counts.items())), steps=steps)
    tmp = output / f"{code}.tmp"
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output / f"{code}.json")
    print(code, len(steps), "steps", report["candidate_pairs"], "pairs",
          report["counts"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plans", type=Path, default=SAMPLE / "plans")
    parser.add_argument("--output", type=Path, default=SAMPLE / "checks")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--timeout", type=float, default=30., help="seconds per boolean")
    parser.add_argument("ids", nargs="*", help="sample IDs, e.g. 01 03")
    args = parser.parse_args()
    if "fork" not in mp.get_all_start_methods():
        parser.error("The isolated OCCT audit requires a platform with fork")
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    items = {item["id"]: item for item in items}
    codes = sorted(set(args.ids or items), key=lambda c: (-items[c]["solid_count"], c))
    args.output.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("fork")) as pool:
        tasks = [pool.submit(check, items[c], args.plans, args.output, args.timeout)
                 for c in codes]
        for task in tasks:
            task.result()


if __name__ == "__main__":
    main()
