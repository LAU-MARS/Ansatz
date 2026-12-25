"""Bundle rotary contact examples and the web solver as an offline HTML file."""

import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent / "fusion360"))
from run import build_page


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    parser.add_argument("--output", type=Path, default=ROOT / "local-data/fusion360/lab/rotary.html")
    args = parser.parse_args()
    scenes = {key: json.loads((HERE / f"{key}.json").read_text(encoding="utf-8"))
              for key in ("cam", "gears", "ratchet", "reducer")}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    build_page(args.pkg.resolve(), scenes, args.output, entry="../rotary_lab/rotary")
    print(args.output)
