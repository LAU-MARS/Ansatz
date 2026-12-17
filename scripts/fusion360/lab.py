"""Build the offline WASM laboratory with the Gallery and original spatial rigs."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np

import door
from fusion_adapter import occurrence_frames, xyz
import gears
import gallery
import spatial_lab
from run import ROOT, WORK, build_page, mesh, save

DATA = gallery.GALLERY.parent
MODELS = DATA / "audit/models"
BENCH = DATA / "bench"
OUT = DATA / "lab"
DRAWER = "56713_c077e606"
LOCK = "53744_eae4849e"
BAR = "60738_365811c2"
ENGINE = "55627_971fde61"
GRIP = "56366_f2495266"
DOOR = "53060_44095911"
ROLLER = gears.SAMPLE
LEVER = "56344_3a89f085"
PEDAL = "56433_67c97ec6"

# Every point is transformed into the solved body's initial coordinate system
# exactly once, before bundling. Nested instances inherit their parent's axes.
STEEL, NAVY, ORANGE, TEAL, BLUE = "#a5b6c2", "#425a6f", "#f68c3e", "#12a495", "#5487b8"


def extract(exe, patterns):
    if not exe:
        raise ValueError("Install 7-Zip or provide --seven-zip")
    subprocess.run([str(exe), "x", str(gallery.GALLERY / gallery.ARCHIVE),
                    "-o" + str(MODELS), "-aos", "-bd", "-bso0", "-r", *patterns], check=True)


def style(sample, name, group):
    if sample == DRAWER:
        return {1: ORANGE, 2: STEEL, 3: TEAL}[group]
    if sample == LOCK:
        return {1: TEAL, 2: ORANGE, 4: NAVY, 6: STEEL}[group]
    if sample == BAR:
        return {1: STEEL, 2: ORANGE, 3: TEAL, 4: BLUE}[group]
    if sample == GRIP:
        if group in (4, 20):
            return ORANGE
        return STEEL if group == 1 else TEAL if group in (22, 23, 21, 19) else NAVY
    if sample == ROLLER:
        return {1: BLUE, 2: TEAL, 6: ORANGE, 3: STEEL}.get(group, NAVY)
    if sample == PEDAL:
        return {1: ORANGE, 2: STEEL, 3: BLUE, 6: NAVY, 9: ORANGE, 11: TEAL}.get(group, NAVY)
    if sample == LEVER:
        return {1: NAVY, 4: TEAL, 5: ORANGE, 7: ORANGE, 8: BLUE}.get(group, STEEL)
    if "Piston" in name:
        return TEAL
    if "Crankshaft" in name or "Gear" in name:
        return ORANGE
    if "Rod" in name or "Lever" in name:
        return BLUE
    return STEEL if group == 30 else NAVY


def mapped(sample, stage, key, title, caption, view, drives, *, up=(0, 1, 0)):
    obj = MODELS / sample
    data = json.loads((obj / "assembly.json").read_bytes())
    m = json.loads((BENCH / sample / "mapping.json").read_bytes())
    positions, axes = occurrence_frames(data, {k: o["id"] for k, o in m["occurrences"].items()})
    model = m["rawModel" if stage >= 3 else "model"]
    centers = {e["id"]: gears.xyz(e["geometry"]["pose"]["translation"]) for e in model["entities"]}
    parts = []
    for uuid, occ in data["occurrences"].items():
        info = m["occurrences"][uuid]
        group, eid = info["group"], info["id" if stage >= 3 else "group"]
        transform = {c + "_axis": xyz(axes[uuid][:, i]) for i, c in enumerate("xyz")}
        transform["origin"] = xyz(positions[info["id"]])
        if stage >= 3 and not np.allclose(centers[eid], positions[eid], rtol=0, atol=1e-9):
            raise ValueError(f"{sample} instance {eid} has stale mapping coordinates")
        name = occ["name"]
        for body, flags in occ.get("bodies", {}).items():
            if not (flags["is_visible"] and occ["is_visible"]):
                continue
            filename = data["bodies"][body]["obj"]
            if Path(filename).name != filename:
                raise ValueError("Invalid OBJ path")
            part = dict(entity=eid, group=group, name=name, color=style(sample, name, group),
                        transform=transform, center=centers[eid].tolist(),
                        casing=name.lower().startswith(("housing", "handle plates", "podstawa",
                                                       "upper housing", "down housing",
                                                       "container:", "wall:", "link cover:")))
            parts.append(mesh(obj / filename, part))
    return dict(id=sample, stage=stage, key=key, title=title, caption=caption,
                model=model, drives=drives, parts=parts, joints=m["joints"],
                view=view, up=up, count=len(data["occurrences"]), groups=len(m["model"]["entities"]),
                sourceIssues=len(m["sourceIssues"]), welds=m["welds"] if stage >= 3 else [],
                representatives=[e["id"] for e in m["model"]["entities"]])


def loop_scenes(examples):
    baseline = json.loads(Path(__file__).with_name("loop_cases.json").read_bytes())
    probes = [c for c in baseline if c["status"] != "passed" or c.get("sweep")]
    scenes = [
        mapped(PEDAL, 4, "loop-pedal", "脚踏翻盖",
               "观察盖板 Rev24 的从动角。按导出姿态假定零位，允许 0° 至 65°。切换 Rev8 可观察大步转动。",
               [1.6, .65, 1], []),
        mapped(LEVER, 4, "loop-lever", "双臂连杆",
               "两根连杆共用铰轴。先向负角度驱动，再请求 +5°，观察接近闭环可达边界时的姿态。",
               [.36, .62, 1.7], []),
    ]
    # Share meshes with stages two and three. The four-bar has no welds, so its
    # merged and raw body coordinates coincide.
    for key, caption in [
        ("engine", "两组曲轴均保留被动自由度。运行往返测试，检查回到零位时的位移。"),
        ("grip", "轮流选择三个铰点，比较两种求解方式回到零位时的位移。夹爪两侧独立驱动。"),
        ("bar", "额外反例。直接求解可到达 +5°，中间却有无法闭合的角度。检查连续运动会在哪里停下。"),
    ]:
        original = next(s for s in examples if s["key"] == key)
        scenes.append(dict(original, key="loop-" + key, sharedParts=key, stage=4, caption=caption))
    for scene in scenes:
        scene["limits"] = [dict(joint_id=j["id"], min=j["min"], max=j["max"])
                           for j in scene["joints"] if not j["internal"]
                           and j["type"] in ("revolute", "prismatic")
                           and (j["min"] is not None or j["max"] is not None)]
        scene["drives"] = [[c["driver"], "sweep" if c.get("sweep") else c["status"], -5, 5, 0]
                           for c in probes if c["id"] == scene["id"]]
        scene["oldDriftCm"] = {c["driver"]: c["driftCm"] for c in probes
                               if c["id"] == scene["id"] and "driftCm" in c}
        if scene["id"] == BAR:
            mapping = json.loads((BENCH / BAR / "mapping.json").read_bytes())
            if scene["model"] != mapping["rawModel"] or scene["welds"] != mapping["welds"]:
                raise ValueError("Closed-loop probes require original instance frames")
    if sum(len(s["drives"]) for s in scenes) != len(probes):
        raise ValueError("Missing scene for a closed-loop regression")
    return scenes


def special(sample, key, title, caption, view, up, drives):
    folder = MODELS / sample
    src = (door if sample == DOOR else gears).make(folder)
    parts = [mesh(folder / v["obj"], dict(v, group=v["entity"], casing=v["name"] == "podstawa:1"))
             for v in src["parts"]]
    sc = dict(id=sample, stage=2, key=key, title=title, caption=caption, view=view, up=up,
              count=len(parts), groups=len(src["model"]["entities"]), model=src["model"],
              parts=parts, drives=drives)
    if sample == DOOR:
        sc["limits"] = [src["min"], src["max"]]
    return sc


def scenes():
    # Drive metadata defines only the controls and the initial view. No pose
    # curves are shipped. Angles are degrees, lengths millimetres in the UI.
    examples = [
        mapped(LOCK, 1, "lock", "门锁组件",
               "把手与锁舌各有一个自由度。切换驱动，观察另一组零件保持原位。源文件没有提供两者的传动关系。",
               [1, -1.55, .86], [[10, "把手", 0, 30, 18], [5, "锁舌", -10, 0, -7]], up=[0, 0, 1]),
        mapped(DRAWER, 1, "drawer", "书桌抽屉",
               "沿原始滑轨把抽屉拉出 300 mm。源数据未指定固定件，本次以桌体为参考，椅子保持原位。",
               [-1.12, .85, 1.35], [[1, "抽屉", 0, 300, 180]]),
        mapped(BAR, 2, "bar", "四杆闭环",
               "从初始位置直接跳到 90°，对比单次求解和连续推进。两条路径都能闭合，观察右侧铰点的位置。",
               [-.36, -.95, 2.35], [[1, "输入杆", 0, 90, 90]]),
        special(DOOR, "door", "铰链门限位",
                "源文件规定了 0° 至 90° 的行程。将输入拖到 110°，查看 Rust 内核返回的实际角度和触发的限位。",
                [.86, -1.5, .94], [0, 0, 1], [[2, "门板", -15, 110, 60]]),
        special(ROLLER, "gears", "手摇辊轮",
                "按 23 齿齿形补入两级 −1 传动。切换到 −0.5 可测试跨圈相位，这是改造工况，网格齿数不变。七根小托辊固定。",
                [-.84, 1.26, -1.32], [0, 1, 0], [[6, "手柄", 0, 720, 181]]),
        mapped(ENGINE, 3, "engine", "活塞与曲轴",
               "切换关节，查看本次重算的橙色零件。保留被动自由度，没有补入齿轮啮合或缸壁接触。",
               [1.15, .62, 1.55], [[9, "曲轴支承 A", -12, 12, 6], [11, "曲轴支承 B", -12, 12, -5],
                                    [19, "曲轴 A", -12, 12, 6], [21, "曲轴 B", -12, 12, -5],
                                    [109, "活塞销", -25, 25, 18], [123, "行星轮", -180, 180, 65]]),
        mapped(GRIP, 3, "grip", "多闭环夹爪",
               "驱动一侧连杆，观察闭环内的被动关节。左右两组可独立驱动，没有假设两侧同步。",
               [-.3, 1.9, -.95], [[23, "右连杆", -15, 15, 12], [18, "左连杆", -12, 12, -8]],
               up=[0, 0, 1]),
        mapped(ROLLER, 3, "rollers", "独立辊轴",
               "这里保留 44 个零件实例和原始关节，不添加齿轮传动。选取一根主轴或托辊，查看复用了多少独立分量。",
               [-.84, 1.26, -1.32], [[6, "手柄", 0, 360, 68], [3, "中间辊", 0, 360, 110],
                                     [4, "末端辊", 0, 360, 58], [35, "小托辊", 0, 360, 80]])
    ]
    return examples + loop_scenes(examples)


def save_inputs(examples):
    folder = OUT / "inputs"
    folder.mkdir(exist_ok=True, parents=True)
    for scene in examples:
        value = scene["model"]
        if scene["stage"] >= 3:
            value = dict(model=value, welds=scene["welds"])
            if scene["stage"] == 4:
                value["limits"] = scene["limits"]
        save(folder / (scene["key"] + ".json"), value)


def main():
    import coordinate_lab

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--extract", action="store_true", help="extract Gallery geometry and metadata")
    parser.add_argument("--seven-zip", type=Path)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    args = parser.parse_args()
    if args.extract:
        local = WORK / "deps/node_modules/7zip-bin/win/x64/7za.exe"
        extract(args.seven_zip or shutil.which("7z") or (local if local.exists() else None),
                ["assembly.json", "*.obj"])
        return
    OUT.mkdir(exist_ok=True, parents=True)
    examples = scenes()
    save_inputs(examples)
    for scene in examples:
        if "sharedParts" in scene:
            del scene["parts"]
            continue
        for part in scene["parts"]:
            # Mesh coordinates are display-only. Solver inputs retain all f64 bits.
            part["positions"] = np.asarray(part["positions"]).round(6).tolist()
            for k in ("transform", "center", "occurrence", "obj"):
                part.pop(k, None)
    summary = json.loads((BENCH / "summary.json").read_bytes())
    incremental = json.loads((BENCH / "incremental.json").read_bytes())
    loops = json.loads((BENCH / "loops.json").read_bytes())
    tracked = json.loads((BENCH / "tracked.json").read_bytes())
    if len({s["solverSha256"] for s in (summary, incremental, loops, tracked)}) != 1:
        raise ValueError("Re-run all benchmarks with the same release CLI")
    for c, inc in zip(summary["cases"], incremental["cases"], strict=True):
        if c["id"] != inc["id"]:
            raise ValueError("Mismatched benchmark sample sets")
        c["incremental"] = inc["status"]
        if inc.get("coordinate"):
            c["drivenDof"] = inc["drivenDof"]
    coordinate_scenes = {s["id"]: s["key"] for s in coordinate_lab.examples()}
    cycle_tests = []
    for c, t in zip(loops["cases"], tracked["cases"], strict=True):
        if (c["id"], c["driver"]) != (t["id"], t["driver"]):
            raise ValueError("Mismatched closed-loop drives")
        item = {k: c.get(k) for k in ("id", "driver", "status", "driftCm", "driftDeg")}
        item["protected"] = {k: t.get(k) for k in ("status", "driftCm", "driftRad", "proof", "maxStepDeg")}
        item["protected"]["reverse"] = t.get("reverse", {}).get("status")
        cycle_tests.append(item)
    payload = dict(examples=examples, counts=summary["counts"], timings=summary.get("timingMs"),
                   cases=summary["cases"], inc=incremental["counts"], loops=loops["counts"],
                   cycleTests=cycle_tests, tracking=tracked["counts"], coordinateScenes=coordinate_scenes)
    build_page(args.pkg.resolve(), payload, OUT / "index.html", entry="lab")
    for n, target in enumerate(["lock", "bar", "engine", "loop-pedal"], start=1):
        (OUT / f"stage-{n}.html").write_text(
            f'<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=index.html#{target}">'
            f'<a href="index.html#{target}">打开第 {n} 阶段</a>', encoding="utf-8")
    print(OUT / "index.html")
    print(coordinate_lab.build(args.pkg, OUT, include_spatial=True))
    print(spatial_lab.build(args.pkg, OUT))


if __name__ == "__main__":
    main()
