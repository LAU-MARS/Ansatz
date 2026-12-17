"""Build a self-contained Gallery lab for named scalar drives and the RCCR loop."""

import argparse
import json
from pathlib import Path

import numpy as np

from bench_tracking import tracking_input
from lab import BENCH, MODELS, OUT, mapped
from run import ROOT, build_page, mesh, save


def examples():
    # View presets and display markers are in the exported assembly frame, cm.
    # Slider ranges are UI examples in mm/degrees, not inferred joint limits.
    return [
        dict(id="61004_4d478625", key="rccr", title="摆缸与飞轮", kind="RCCR 闭环",
             description="转动飞轮，观察活塞杆伸缩和缸体摆动。改由缸体驱动时，试试越过闭环边界。",
             note="分支符号随输入关节定义。浅色垫片未连接，保持原位。反装可能导致活塞脱离缸体。",
             view=[.24, 1.7, .78], up=[0, 0, -1], center=[-6.2, 1, 0], size=[29, 16.8],
             focus=14, controls=[
                 dict(id=1, label="Rev1 · 飞轮", axes=[[None, -360, 360]], marker=[.714, .9, 2.396]),
                 dict(id=6, label="Rev6 · 缸体", axes=[[None, -35, 35]], marker=[3.58, 2, .8]),
                 dict(id=5, label="Cyl5 · 曲柄销",
                      axes=[["rotation", -360, 360], ["slide", -10, 10]],
                      probe="slide", marker=[-.7, .45, -.16]),
                 dict(id=8, label="Cyl8 · 活塞",
                      axes=[["slide", -40, 20], ["rotation", -20, 20]],
                      probe="rotation", marker=[.12, .5, 0])]),
        dict(id="62355_3e810bc9", key="ball", title="VIVE 球头支架", kind="球副",
             description="依次调节三个轴的扭转角，观察支杆朝向和剩余自由度。球心始终固定。",
             note="绕参考件局部 X、Y、Z 轴分别测量扭转角。未连接的锁紧螺母保持原位。",
             view=[.74, -1.62, .75], up=[0, 0, 1], center=[0, 0, 5], size=[15, 14.3],
             focus=10, controls=[dict(id=1, label="Ball1 · 万向球头",
                                      axes=[["rx", -35, 35], ["ry", -35, 35], ["rz", -65, 65]],
                                      marker=[-1.19, -.46, 5.21])]),
        dict(id="57157_92f889bf", key="plane", title="平面转盘", kind="平面副",
             description="沿面内 U、V 两个方向平移，再绕法向旋转。径向标记能显示圆盘的转动。",
             note="根组件作为固定件。U、V 由参考面的法向确定，均采用导出姿态为零位。",
             view=[.83, 1.49, .55], up=[0, 1, 0], center=[0, 11, 0], size=[35, 47],
             focus=19, controls=[dict(id=1, label="Planar1 · 圆盘",
                                      axes=[["u", -30, 30], ["v", -30, 30], ["rotation", -180, 180]],
                                      marker=[0, .51, 3.42])]),
        dict(id="55247_13a4b5ed", key="screws", title="双螺钉支架", kind="圆柱副",
             description="分别拉出两颗螺钉，再调整转角。两个圆柱副各自保留轴向和绕轴两个自由度。",
             note="选用中间支架作为参考。两块无关节的零件保持原位，未施加螺纹传动。",
             view=[1.8, .83, .67], up=[0, 1, 0], center=[.5, 1.75, 2.4], size=[18.5, 13.3],
             focus=8, controls=[dict(id=n, label=f"Cyl{n} · {name}螺钉",
                                     axes=[["slide", -18, 0], ["rotation", -360, 360]],
                                     marker=[.46, sign*1.06, 0])
                                for n, name, sign in [(1, "上", 1), (2, "下", -1)]]),
        dict(id="57874_65a5dd8b", key="plate", title="六柱安装板", kind="圆柱副",
             description="任选一颗 M3 螺钉，沿轴拉出再旋转。切换关节后，已经设定的坐标仍然生效。",
             note="选用顶板作为参考件。底板、顶板和六根立柱按源装配的刚性连接求解。",
             view=[1.8, .55, 1.24], up=[0, 0, 1], center=[2.4, 5.26, 1.1], size=[25, 18],
             focus=6, controls=[dict(id=n, label=f"Cyl{n} · 螺钉 {n-7}",
                                     axes=[["slide", 0, 15], ["rotation", -360, 360]],
                                     marker=[.24, 0, .129]) for n in range(8, 14)]),
    ]


def prepare(spec):
    sample = spec["id"]
    source = json.loads((MODELS / sample / "assembly.json").read_bytes())
    mapping = json.loads((BENCH / sample / "mapping.json").read_bytes())
    spec["input"] = tracking_input(mapping)
    scene = mapped(sample, 6, spec["key"], spec["title"], "", spec["view"], [])
    if spec["input"]["model"] != scene["model"] or spec["input"]["welds"] != scene["welds"]:
        raise ValueError(f"{sample} inconsistent benchmark mapping")
    parts = scene["parts"]
    # For Planar1, occurrence_two is the root itself. Its five stationary
    # meshes have world coordinates and are absent from source.occurrences.
    if "root" in mapping["occurrences"]:
        info = mapping["occurrences"]["root"]
        for body, flags in source["root"]["bodies"].items():
            if flags["is_visible"]:
                filename = source["bodies"][body]["obj"]
                if Path(filename).name != filename:
                    raise ValueError("Invalid OBJ path")
                parts.append(mesh(MODELS / sample / filename,
                                  dict(entity=info["id"], group=info["group"])))
    # Only the render geometry is rounded. Keep solver input at full precision.
    spec["parts"] = [dict(entity=p["entity"], group=p["group"], indices=p["indices"],
                          positions=np.asarray(p["positions"]).round(6).tolist()) for p in parts]
    spec["groups"] = scene["groups"]
    spec["context"] = mapping["context"]
    ids = {p["entity"] for p in parts}
    groups = {o["id"]: o["group"] for o in mapping["occurrences"].values()}
    by_id = {j["id"]: j for j in mapping["joints"]}
    for control in spec["controls"]:
        joint = by_id[control["id"]]
        if joint["b"] not in ids or joint["internal"]:
            raise ValueError(f"{sample} missing moving part for {control['label']}")
        control.update(entity=joint["b"], group=groups[joint["b"]], origin=joint["origin"],
                       reference=joint["a"])
        # Convert the visual witness offset into the driven body's local frame.
        entity = next(e for e in scene["model"]["entities"] if e["id"] == joint["b"])
        t = entity["geometry"]["pose"]["translation"]
        control["marker"] = (np.asarray(control["marker"]) + joint["origin"]
                             - [t[k] for k in "xyz"]).tolist()
        parent = next(e for e in scene["model"]["entities"] if e["id"] == joint["a"])
        t = parent["geometry"]["pose"]["translation"]
        control["pivot"] = (np.asarray(joint["origin"]) - [t[k] for k in "xyz"]).tolist()
    return spec


def build(pkg, output, *, include_spatial=False):
    folder = output / "inputs"
    folder.mkdir(exist_ok=True, parents=True)
    scenes = [prepare(spec) for spec in examples()]
    for scene in scenes:
        save(folder / f"coordinate-{scene['key']}.json", scene["input"])
    path = output / "stage-6.html"
    build_page(pkg.resolve(), dict(examples=scenes, gallery=(output / "index.html").is_file(),
                                   spatial=include_spatial or (output / "stage-5.html").is_file()),
               path, entry="coordinate_lab")
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    args = parser.parse_args()
    print(build(args.pkg, args.output))
