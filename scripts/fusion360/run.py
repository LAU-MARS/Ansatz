"""Fetch, solve, validate, and build the offline assembly viewer."""

import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np

import door
import gallery
import gears
from verify import verify

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
WORK = ROOT / "target/fusion360"
EXE = ".exe" if os.name == "nt" else ""
ADAPTERS = [(gears.SAMPLE, gears), ("53060_44095911", door)]


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                    encoding="utf-8")


def mesh(path, part):
    """Read Gallery triangles. B-Rep edge/vertex records aren't triangles."""
    vertices, faces = [], []
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = line.split()
        if line.startswith("v "):
            vertices.append([float(v) for v in fields[1:4]])
        elif line.startswith("f "):
            if len(fields) != 4:
                raise ValueError(f"Non-triangle in {path}")
            faces.extend(int(s.split("/")[0])-1 for s in fields[1:])
    vertices = np.array(vertices)
    if not faces or min(faces) < 0 or max(faces) >= len(vertices):
        raise ValueError(f"Invalid triangle indices in {path}")
    if "transform" in part:
        vertices = gears.world_points(vertices, part["transform"]) - part["center"]
    return {**part, "positions": vertices.round(9).ravel().tolist(), "indices": faces}


def build_page(pkg, scenes, output, entry="viewer"):
    deps = WORK / "deps/node_modules"
    wasm = (pkg / "ansatz_wasm_bg.wasm").read_bytes()
    esbuild = deps / "esbuild/bin/esbuild"
    # Windows uses the JS launcher, Unix installs may replace it with a binary.
    command = ["node", esbuild] if os.name == "nt" else [esbuild]
    bundle = subprocess.check_output([
        *command, HERE / (entry + ".js"), "--bundle",
        "--minify", "--format=esm", f"--alias:ansatz={pkg / 'ansatz_wasm.js'}"
    ], env={**os.environ, "NODE_PATH": str(deps)}).decode("utf-8")
    payload = json.dumps(scenes, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    template = (HERE / (entry + ".html")).read_text(encoding="utf-8")
    notices = (deps / "three/LICENSE", ROOT / "LICENSE", ROOT / "THIRD_PARTY_NOTICES.txt")
    licenses = "\n".join(p.read_text(encoding="utf-8") for p in notices)
    html = (template.replace("<!--LICENSE-->", f"<!--\n{licenses}\n-->")
            .replace("__WASM__", base64.b64encode(wasm).decode("ascii"))
            .replace("__SCENES__", payload.replace("<", r"\u003c"))
            .replace("/*BUNDLE*/", bundle.replace("</script", r"<\/script")))
    output.write_text(html, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path, default=ROOT, help="checkout with release and pkg-web builds")
    parser.add_argument("--output", type=Path, help="new directory for reports and HTML")
    args = parser.parse_args()
    engine = args.engine.resolve()
    solver = engine / "target/release" / ("ansatz-cli" + EXE)
    evaluator = engine / "evolve/target/release" / ("ansatz-eval" + EXE)
    pkg = engine / "crates/ansatz-wasm/pkg-web"
    for f in [solver, evaluator, pkg / "ansatz_wasm_bg.wasm", WORK / "deps/node_modules/esbuild/bin/esbuild"]:
        if not f.is_file():
            parser.error(f"Missing {f}. See scripts/fusion360/README.md")
    data = gallery.GALLERY.parent
    data.mkdir(exist_ok=True, parents=True)
    output = (args.output.resolve() if args.output else
              Path(tempfile.mkdtemp(prefix="motion-", dir=data)))
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        parser.error(f"Choose a new output directory. Existing results at {output}")
    print(output, flush=True)
    summary = {"sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in (solver, evaluator, pkg / "ansatz_wasm_bg.wasm")}, "samples": {}}
    scenes = []
    for sample_id, adapter in ADAPTERS:
        folder = gallery.fetch(sample_id)
        scene = adapter.make(folder)
        out = output / sample_id
        reports = verify(scene, out, solver, evaluator)
        checks = adapter.check(scene, reports)
        if adapter is gears:
            checks["couplingTest"] = gears.check_coupling(out, solver)
        parity = json.loads(subprocess.check_output(["node", HERE / "parity.mjs", pkg, out]))
        stats = {"id": sample_id, "geometry": checks, "wasm": parity,
                 "eval": json.loads((out / "suite.json").read_bytes())["summary"],
                 "maxResidual": max(abs(r["diagnostics"]["max_residual"]["residual"]) for r in reports),
                 "maxIterations": max(r["diagnostics"]["iterations"] for r in reports)}
        summary["samples"][sample_id] = stats
        print(json.dumps(stats), flush=True)
        view = {k: v for k, v in scene.items() if not k.startswith("_")}
        view["parts"] = [mesh(folder / p["obj"], p) for p in scene["parts"]]
        view["stats"] = stats
        scenes.append(view)
        save(out / "mapping.json", {k: v for k, v in scene.items() if not k.startswith("_")})
    save(output / "summary.json", summary)
    build_page(pkg, scenes, output / "index.html")
    print(output / "index.html")


if __name__ == "__main__":
    main()
