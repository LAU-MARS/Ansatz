"""Audit initial STEP interference with OCCT solid booleans, in mm and mm³.

The broad phase rejects strictly separated world-space bounding boxes. The
narrow phase retains very small volumes and all unresolved pairs. Only a
successful, warning-free empty common of valid solids qualifies as clear.
This does not check motion between poses.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from io import BytesIO
from itertools import combinations
import json
import math
import multiprocessing as mp
from pathlib import Path

import OCP
from OCP.BOPAlgo import BOPAlgo_BOP, BOPAlgo_COMMON
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

from export_meshes import SAMPLE, leaves

# This threshold labels very small *positive* volumes as ambiguous, never
# as clear. It has no bearing on the allowed geometric clearance.
SMALL_MM3 = 1e-6


def volume(shape):
    props = GProp_GProps()
    error = BRepGProp.VolumeProperties_s(shape, props, 1e-7, True)
    return props.Mass(), error


def message(dump):
    buffer = BytesIO()
    dump(buffer)
    return " ".join(dict.fromkeys(buffer.getvalue().decode(errors="replace").split()))[:512]


def bounds(solid):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(solid, box, False, False)
    return box.Get()


def common(a, b):
    op = BOPAlgo_BOP()
    op.SetOperation(BOPAlgo_COMMON)
    op.SetRunParallel(False)
    op.SetNonDestructive(True)
    op.AddArgument(a)
    op.AddTool(b)
    op.Perform()
    if op.HasErrors():
        return dict(status="error", volume_mm3=None, reason=message(op.DumpErrors))
    shape = op.Shape()
    if shape.IsNull():
        return dict(status="error", volume_mm3=None, reason="null result")
    warnings = []
    if op.HasWarnings():
        warnings.append(message(op.DumpWarnings) or "boolean warning")
    if not BRepCheck_Analyzer(shape).IsValid():
        warnings.append("invalid common")
    solids = TopExp_Explorer(shape, TopAbs_SOLID)
    volumes = []
    while solids.More():
        value, error = volume(solids.Current())
        if not math.isfinite(value):
            return dict(status="uncertain", volume_mm3=None, reason="nonfinite common volume")
        if value <= SMALL_MM3:
            warnings.append("small or nonpositive common volume")
        if not math.isfinite(error) or error > 1e-4:
            warnings.append("volume integration uncertainty")
        volumes.append(value)
        solids.Next()
    total = math.fsum(volumes)
    # A valid-looking Boolean may return an entire operand for nearly
    # coincident faces. Reject a common extending outside either input.
    if volumes:
        result = bounds(shape)
        for operand in (a, b):
            box = bounds(operand)
            if any(result[d] < box[d] - 1e-6 or result[d+3] > box[d+3] + 1e-6
                   for d in range(3)):
                warnings.append("common exceeds input bounds")
                break
    if warnings:
        return dict(status="uncertain", volume_mm3=total, reason="; ".join(sorted(set(warnings))))
    return dict(status="overlap" if volumes else "clear", volume_mm3=total)


def compare(connection, a, b):
    try:
        connection.send(common(a, b))
    except Exception as exc:
        connection.send(dict(status="error", volume_mm3=None, reason=str(exc)[:512]))
    finally:
        connection.close()


def guarded(a, b, timeout):
    # Each native call gets its own process. A kernel hang or an abort must
    # leave the pair unresolved rather than terminating the other checks.
    ctx = mp.get_context("fork")
    reader, writer = ctx.Pipe(duplex=False)
    process = ctx.Process(target=compare, args=(writer, a, b))
    process.start()
    writer.close()
    try:
        process.join(timeout)
        if process.is_alive():
            process.kill()
            process.join()
            return dict(status="timeout", volume_mm3=None, reason="boolean timed out")
        if process.exitcode != 0:
            return dict(status="error", volume_mm3=None, reason=f"boolean exit {process.exitcode}")
        return reader.recv()
    finally:
        reader.close()
        process.close()


def checked_parts(item):
    """Recover world placements and verify frozen IDs before testing any pair."""
    code = item["id"]
    step = SAMPLE / "step" / f"{code}.step"
    if sha256(step.read_bytes()).hexdigest() != item["sha256"]:
        raise ValueError(f"Changed source {step}")
    parts = list(leaves(step))
    frozen = json.loads((SAMPLE / "parts" / f"{code}.json").read_text(encoding="utf-8"))
    invalid = []
    for i, ((info, shape), part) in enumerate(zip(parts, frozen, strict=True), 1):
        if (i != part["id"] or info["occurrence"] != part["occurrence"] or
                any(math.dist(info[k], part[k]) > 1e-6 for k in ("min", "max"))):
            raise ValueError(f"Occurrence mismatch in {code} #{i}")
        if not BRepCheck_Analyzer(shape).IsValid():
            invalid.append(i)
    return parts, invalid


def check_pair(a, b, i, j, invalid, timeout):
    row = guarded(a, b, timeout)
    if (i in invalid or j in invalid) and row["status"] not in ("error", "timeout"):
        row.update(status="invalid", reason="invalid input solid" +
                   ("; " + row["reason"] if row.get("reason") else ""))
    return row


def audit(item, output, timeout):
    code = item["id"]
    parts, invalid = checked_parts(item)
    pairs = []
    for i, j in combinations(range(1, len(parts) + 1), 2):
        (p, a), (q, b) = parts[i - 1], parts[j - 1]
        if any(p["min"][k] > q["max"][k] or q["min"][k] > p["max"][k] for k in range(3)):
            continue
        row = check_pair(a, b, i, j, invalid, timeout)
        pairs.append(dict(a=i, b=j, **row))

    counts = dict(sorted(Counter(r["status"] for r in pairs).items()))
    report = dict(id=code, sha256=item["sha256"], part_count=len(parts), ocp=OCP.__version__,
                  invalid_parts=invalid, small_mm3=SMALL_MM3, counts=counts, pairs=pairs)
    tmp = output / f"{code}.tmp"
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(output / f"{code}.json")
    print(code, counts, "invalid", invalid, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=SAMPLE / "audit")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--timeout", type=float, default=30., help="seconds per boolean")
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    if "fork" not in mp.get_all_start_methods():
        parser.error("The isolated OCCT audit requires a platform with fork")
    items = json.loads((SAMPLE / "manifest.json").read_text(encoding="utf-8"))["items"]
    items = {item["id"]: item for item in items}
    args.output.mkdir(exist_ok=True, parents=True)
    codes = sorted(args.ids or items, key=lambda c: -items[c]["solid_count"])
    with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("fork")) as pool:
        tasks = [pool.submit(audit, items[c], args.output, args.timeout) for c in codes]
        for task in tasks:
            task.result()


if __name__ == "__main__":
    main()
