"""Make an offline WASM clamp experiment with a measured thread lead.

The Gallery file contains a cylindrical joint with independent coordinates.
Only this explicitly labeled copy gains a helical joint. The original model
and the frozen Gallery suite keep their original semantics.
"""
import argparse
from copy import deepcopy
import math
import os
from pathlib import Path
import shutil

import numpy as np

from bench_tracking import tracking_input
from reliability_lab import DEPS, OUT, ROOT, parts, source_data
from run import build_page, save


SAMPLE = dict(id="82401_c5e8a654", volume="06", driver=1)


def lead_from_crest(points, radius, lo, hi):
    """Fit both flanks of one crest in the +Y frame. Mesh units are cm."""
    x, y, z = points.T
    crest = np.flatnonzero((abs(np.hypot(x, z) - radius) < 1e-5) & (lo < y) & (y < hi))
    if len(crest) < 400:
        raise ValueError("Insufficient crest samples for the selected thread")
    order = crest[np.argsort(y[crest])]
    # Positive rotation about Y carries +X towards -Z. Each axial station
    # has paired crest edges. Their angular midpoint follows a single helix.
    stations, counts = np.unique(y[order], return_counts=True)
    if np.any(counts != 2):
        raise ValueError("Unexpected crest tessellation")
    phase = np.unwrap(np.arctan2(-z[order], x[order])).reshape(-1, 2).mean(axis=1)
    slope, intercept = np.polyfit(stations, phase, 1)
    fit_error = np.max(abs(phase - (slope * stations + intercept)))
    if not (math.isfinite(slope) and abs(slope) > 1 and fit_error < 1e-4):
        raise ValueError("Thread fit failed")
    return dict(lead=math.tau / slope, samples=len(crest), error=float(fit_error))


def prepare(output, sevenzip):
    source, scene = source_data(SAMPLE)
    meshes = parts(SAMPLE, source, scene, output / "reliability/meshes", sevenzip)
    payload = deepcopy(tracking_input(scene))
    joint = next(c["kind"] for c in payload["model"]["constraints"] if c["id"] == SAMPLE["driver"])
    if (joint["type"] != "cylindrical" or (joint["a"], joint["b"]) != (1, 2)
            or payload["welds"] != [[2, 3], [2, 4]]
            or any(joint[k]["direction"] != dict(x=0, y=1, z=0) for k in ("a_axis", "b_axis"))):
        raise ValueError("Expected the Gallery clamp, two rigid attachments and a +Y cylinder")
    # These crest radii and unclipped axial ranges are specific to this OBJ.
    vertices = {m["entity"]: np.asarray(m["positions"]).reshape(-1, 3) for m in meshes}
    external = lead_from_crest(vertices[2], .49250, .73, 8.70)
    internal = lead_from_crest(vertices[1] - [0, 0, 3.8], .42630, 8.26, 10.15)
    if any(abs(f["lead"] - .15) > 1e-6 for f in (external, internal)):
        raise ValueError("Both measured +Y thread leads must agree with +1.50 mm/rev")
    joint.update(type="helical", lead=round(external["lead"], 6))
    bound, = payload["limits"]
    if (bound["joint_id"] != 1 or bound["coordinate"] != "slide"
            or bound["min"] != 0 or not math.isclose(bound["max"], 5.18)):
        raise ValueError("Unexpected Gallery travel")
    # Opening is the Y separation of the two jaw faces. This is a visual
    # witness, not a new contact constraint or a value used in the solver.
    body = vertices[1]
    jaw = body[(body[:, 1] < 3) & (body[:, 2] > 2.8), 1].max()
    pad = vertices[4][:, 1].min()
    return dict(input=payload, parts=meshes, sample=SAMPLE["id"], external=external,
                internal=internal, jaw=float(jaw), pad=float(pad),
                replay=(output / "reliability.html").is_file(),
                gallery=(output / "index.html").is_file())


def build(output, pkg, sevenzip):
    inputs = output / "inputs"
    inputs.mkdir(parents=True, exist_ok=True)
    example = prepare(output, sevenzip)
    save(inputs / "helical-clamp.json", example["input"])
    page = output / "helical.html"
    build_page(pkg.resolve(), example, page, entry="helical_lab")
    return page


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    parser.add_argument("--seven-zip", default=shutil.which("7z") or shutil.which("7za") or (
        DEPS / "7zip-bin/win/x64/7za.exe" if os.name == "nt" else None))
    args = parser.parse_args()
    print(build(args.output, args.pkg, args.seven_zip))
