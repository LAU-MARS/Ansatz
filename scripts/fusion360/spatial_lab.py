"""Build the offline spatial linkage lab with no Gallery assets or services."""

import argparse
import math
from pathlib import Path

from bench_spatial import Loop
from run import ROOT, build_page, save
from spatial_cases import narrow_gap, scenes

OUT = ROOT / "local-data/fusion360/lab"


def build(pkg, output):
    folder = output / "inputs"
    folder.mkdir(exist_ok=True, parents=True)
    examples = scenes() + [narrow_gap()]
    for item in examples:
        save(folder / f"spatial-{item['key']}.json", item["input"])
        if item["safe"][1] < 180:
            # These three reference geometries have a symmetric gap about
            # their witness. This annotation never controls solver motion.
            witness = item.get("witness", 90.)
            loop = Loop(item, 2)
            edge = math.degrees(loop.boundary(
                witness=math.radians(witness), target=math.radians(item["max"])))
            other = 2*witness - edge
            if abs(loop.clearance(math.radians(other))) > 1e-8:
                raise ValueError("Unexpected asymmetric interval")
            item["gap"] = [edge, other]
    path = output / "stage-5.html"
    build_page(pkg.resolve(), dict(examples=examples, gallery=(output / "index.html").is_file(),
                                   coordinates=(output / "stage-6.html").is_file()),
               path, entry="spatial_lab")
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    args = parser.parse_args()
    print(build(args.pkg, args.output))
