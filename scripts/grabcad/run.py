"""Build an offline CNC disassembly lab from the author's pinned STEP export."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
from urllib.request import urlopen

from geometry import blockers, load, THREADS
from verify import verify

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GRABCAD = "https://grabcad.com/library/table-for-5-axis-cnc-with-2-rotary-axis-1"
REV = "19028bbda0c3fb6a297fb9d8fe7e418c4830d389"
STEP = f"https://raw.githubusercontent.com/mallemann/ac-rotary-table/{REV}/cad/step/ABC-Table-BG.step"
DIGEST = "6d7bb5c071ae37b8c835290507d687f190936dfa287c7a63843e0b8d39587b27"
CLI = ROOT / "target/release" / ("ansatz-cli.exe" if os.name == "nt" else "ansatz-cli")
LAB = ROOT / "local-data/grabcad/lab"
LEAD = 0.7  # Explicit right-hand M4 coarse assumption. STEP has smooth cylinders.
NAMES = {
    29: "左轴承座", 30: "角接触轴承", 31: "底脚", 34: "左端盖",
    38: "右轴承座", 39: "径向轴承", 40: "右端盖",
}
SCENES = {"right": range(38, 45), "left": range(29, 38)}


def source(path):
    if not path.exists():
        with urlopen(STEP, timeout=90) as response:
            raw = response.read()
        if sha256(raw).hexdigest() != DIGEST:
            raise ValueError("Unexpected upstream STEP checksum")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(raw)
    if sha256(path.read_bytes()).hexdigest() != DIGEST:
        raise ValueError(f"Expected the pinned STEP export at {path}")
    return path


def run(cli, folder, name, command, request):
    prefix = folder / f"{name}.{command}"
    data = json.dumps(request, indent=2, allow_nan=False).encode()
    Path(f"{prefix}.json").write_bytes(data + b"\n")
    result = subprocess.run([cli, command], input=data, capture_output=True, timeout=120)
    if result.returncode not in (0, 1):
        raise RuntimeError(f"{prefix}: {result.stderr.decode()}")
    report = json.loads(result.stdout)
    Path(f"{prefix}.report.json").write_bytes(result.stdout)
    if not report["complete"] or result.returncode:
        raise RuntimeError(f"{prefix} blocked: {report['blocked']}")
    return report


def planning(parts, base):
    rows = []
    for i, part in parts.items():
        row = dict(id=i, min=part["min"], max=part["max"], fixed=(i == base))
        if i != base:
            sign = THREADS.get((i, base), -1 if i in (30, 34) else 1)
            row["directions"] = [dict(axis=[0, 0, sign], blockers=blockers(parts, i, sign))]
            if i in (32, 33):
                # One operator preference: finish the front before flipping the left holder.
                row["after"] = [30]
        rows.append(row)
    return dict(parts=rows, clearance=35.0)


def xyz(x, y, z):
    return dict(x=x, y=y, z=z)


def recipe(parts, base, plan):
    entities = []
    for i, part in parts.items():
        origin = xyz(0, 0, 0) if i == base else xyz(*part["center"])
        pose = dict(translation=origin, rotation=dict(vector=[0, 0, 0]))
        entities.append(dict(id=i, geometry=dict(type="rigid3", pose=pose)))
    constraints = [dict(id=base, kind=dict(type="fixed", a=base))]
    steps, limits, groups = [], [], []
    for step in plan["steps"]:
        i = step["id"]
        sign = step["axis"][2]
        screw = (i, base) in THREADS
        direction = xyz(0, 0, sign)
        joint = dict(type="helical" if screw else "prismatic", a=base, b=i,
                     a_axis=dict(origin=xyz(*parts[i]["center"]), direction=direction),
                     b_axis=dict(origin=xyz(0, 0, 0), direction=direction))
        start = len(steps)
        target = step["distance"]
        if screw:
            joint["lead"] = LEAD
            # The housing face is the assumed end of threaded engagement.
            target = (parts[base]["max"][2] - parts[i]["min"][2] if sign > 0
                      else parts[i]["max"][2] - parts[base]["min"][2])
            if not 0 < target < step["distance"]:
                raise ValueError(f"Unexpected thread engagement of part {i}")
        constraints.append(dict(id=i, kind=joint))
        channel = dict(coordinate="slide") if screw else {}
        limits.append(dict(joint_id=i, min=0, max=target, **channel))
        steps.append(dict(action="drive", joint_id=i, target=target,
                          duration_ms=round(480 * target / LEAD) if screw else 1800, **channel))
        steps.append(dict(action="release", constraints=[i]))
        if screw:
            steps.append(dict(action="translate", id=i, duration_ms=1100,
                              offset=[0, 0, step["offset"][2] - sign * target]))
        groups.append((start, len(steps)))
    request = dict(model=dict(entities=entities, constraints=constraints), limits=limits, steps=steps)
    return request, groups


def part_name(i):
    if i in NAMES:
        return NAMES[i]
    if i < 34:
        return f"底脚螺钉 {i-31} · M4×25"
    if i < 38:
        return f"内六角螺钉 {i-34} · M4×12"
    return f"沉头螺钉 {i-40} · M4×10"


def clip(parts, base, step, segments, target):
    i = step["id"]
    duration = sum(s["duration_ms"] for s in segments)
    elapsed = 0
    frames = []
    for segment in segments:
        for frame in segment["frames"]:
            if elapsed and frame["t"] == 0:
                continue
            if [p["id"] for p in frame["poses"]] != [i]:
                raise ValueError(f"Unexpected passive motion while removing part {i}")
            pose = frame["poses"][0]
            delta = [x - y for x, y in zip(pose["translation"], parts[i]["center"])]
            t = (elapsed + frame["t"] * segment["duration_ms"]) / duration
            frames.append(dict(t=t, poses=[dict(pose, translation=delta)]))
        elapsed += segment["duration_ms"]

    if (i, base) in THREADS:
        label = part_name(i).split(" · ")[0]
        detail = f"沿螺旋副旋出 {target:.2f} mm，脱离座体后沿轴线取走。"
        reverse = f"沿轴线送至孔口，再旋入 {target:.2f} mm，回到装配位。"
        evidence = "螺旋副 · 假设右旋 0.7 mm/圈"
    else:
        label = part_name(i)
        direction = "+Z" if step["axis"][2] > 0 else "−Z"
        detail = f"沿 {direction} 移动 {target:.1f} mm，移出装配范围后解除导向。"
        reverse = f"沿原导向轴送回 {target:.1f} mm，恢复安装位置。"
        evidence = "移动副 · 轴向导向假设"
    return dict(id=i, label="拆下" + label, assembly_label="装入" + label,
                detail=detail, assembly_detail=reverse, evidence=evidence,
                guided_until=segments[0]["duration_ms"] / duration,
                peak_residual=segments[0]["max_residual"],
                duration_ms=duration, frames=frames)


def sample(cli, folder, name, meshes):
    ids = SCENES[name]
    base = ids.start
    parts = {i: meshes[i] for i in ids}
    paths = planning(parts, base)
    plan = run(cli, folder, name, "plan", paths)
    request, groups = recipe(parts, base, plan)
    result = run(cli, folder, name, "sequence", request)
    verify(folder, name)
    clips = [clip(parts, base, step, result["segments"][a:b], request["steps"][a]["target"])
             for step, (a, b) in zip(plan["steps"], groups, strict=True)]
    obstructions = {p["id"]: p["directions"][0]["blockers"] for p in paths["parts"] if not p["fixed"]}
    for item in clips:
        item["blockers"] = obstructions[item["id"]]
    print(name, [s["id"] for s in clips], sum(len(s["frames"]) for s in clips), "keyframes")
    palette = {base: "#526f89", base+1: "#436270", 40: "#75a6ad", 34: "#75a6ad", 31: "#708da4"}
    display = [dict(id=i, name=part_name(i), color=palette.get(i, "#b5c2cc"), pivot=p["center"],
                    positions=[round(x, 5) for x in p["positions"]], indices=p["indices"])
               for i, p in parts.items()]
    return dict(id=name, title="双轴转台 · " + part_name(base), source=GRABCAD,
                description="轴向网格采样判断遮挡，按原轨迹逆序装入。未校验旋转扫掠。",
                camera=[.50, .36, 1 if name == "right" else -1], up=[0, 1, 0],
                parts=display, steps=clips)


def bundle(cases, page, deps, *, credit=None):
    esbuild = deps / "esbuild/bin/esbuild"
    command = ["node", esbuild] if os.name == "nt" else [esbuild]
    script = subprocess.check_output([*command, HERE / "viewer.js", "--bundle", "--minify",
                                      "--format=iife"], env={**os.environ, "NODE_PATH": str(deps)}).decode()
    licenses = "\n".join(p.read_text(encoding="utf-8") for p in [deps / "three/LICENSE", ROOT / "LICENSE"])
    payload = json.dumps(dict(cases=cases), allow_nan=False, ensure_ascii=False, separators=(",", ":"))
    template = (HERE / "viewer.html").read_text(encoding="utf-8")
    if credit is None:
        credit = f"ABC-Table-BG, Martin Allemann. {GRABCAD}\n{STEP}\nSee the upstream CAD README for third-party components."
    page.write_text(template.replace("<!--LICENSE-->", f"<!--\n{credit}\n{licenses}\n-->")
                    .replace("/*DATA*/", payload.replace("<", r"\u003c"))
                    .replace("<!--BUNDLE-->", "<script>" + script.replace("</script", r"<\/script")
                             + "</script>"), encoding="utf-8")
    print(page)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=Path, default=ROOT / "target/grab-source/ABC-Table-BG.step")
    parser.add_argument("--output", type=Path, default=LAB)
    parser.add_argument("--cli", type=Path, default=CLI)
    parser.add_argument("--deps", type=Path, default=ROOT / "target/fusion360/deps/node_modules")
    args = parser.parse_args()
    inputs = args.output / "inputs"
    inputs.mkdir(parents=True, exist_ok=True)
    data = load(source(args.step))
    bundle([sample(args.cli, inputs, key, data) for key in SCENES],
           args.output / "index.html", args.deps.resolve())
