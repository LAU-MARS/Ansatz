"""Build the offline assembly collision lab from Fusion Gallery volume 04.

Use lab.py --extract once to unpack assembly.json and OBJ files into
local-data/fusion360/audit/models. The mapping and initial poses are rebuilt
from those files, without the benchmark cache, recorded motion or proxy shapes.
"""

import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import subprocess

import numpy as np

from bench_tracking import tracking_input
from fusion_adapter import convert, occurrence_frames, xyz
from lab import ENGINE, GRIP, LEVER, MODELS, OUT, PEDAL
from run import ROOT, build_page, mesh


# Each list identifies surfaces already touching (or within 0.001 cm) in
# the exported assembly, including pins, bearings, flush faces and pre-existing
# interferences. Welded pairs are skipped automatically by the Rust guard.
# Keep these explicit and tied to the occurrence order of each assembly.json.
# Never derive exemptions from an attempted motion or discard all joint pairs.
INITIAL_CONTACTS = {
    GRIP: {
        1: [2, 5, 19, 22, 23, 24], 2: [3], 3: [5, 24], 4: [24], 8: [25],
        19: [21], 20: [23], 21: [22, 23], 25: [26],
    },
    PEDAL: {
        1: [3, 6, 9], 2: [3], 3: [4, 13], 6: [7, 8, 13], 9: [10, 11, 23],
        19: [20, 23], 20: [21], 22: [23], 23: [24],
    },
    LEVER: {
        1: [20], 2: [11], 3: [4, 8, 12, 13, 19], 4: [5, 7, 64, 70], 5: [8],
        7: [8, 64, 67], 8: [19, 60, 67], 12: [13], 15: [16], 19: [54, 55, 56, 57],
        20: [25, 26, 27, 28], 25: [34], 26: [35], 27: [33], 28: [36],
        60: [61], 63: [64], 66: [67],
    },
    ENGINE: {
        1: [88, 94, 100, 102], 2: [5], 3: [7, 67, 76, 77], 4: [89, 95, 101, 103],
        5: [6, 12, 13, 31, 46, 51], 6: [8], 7: [67], 9: [12, 20, 22, 45, 49, 50, 64, 117, 118],
        10: [20, 22, 45, 64], 11: [27, 145], 14: [15, 28, 29, 42, 61, 62, 78, 80, 110, 111],
        15: [17, 29], 17: [23, 63, 65, 79, 81, 105, 107, 110, 111], 18: [30, 41],
        19: [59, 60, 68, 69, 106, 109, 112, 113, 114], 20: [22, 43, 45, 64, 104, 108, 112, 113, 114],
        21: [25, 42], 22: [45, 64], 23: [33, 53, 54], 24: [35], 25: [42, 52], 26: [105, 107],
        27: [80, 145], 28: [35], 29: [35, 110, 111], 30: [41],
        31: [67, 88, 89, 138, 139, 140, 141, 142, 143, 144], 32: [43, 55, 56], 34: [44, 57, 58],
        36: [39, 104, 108], 37: [40, 106, 109], 42: [52], 43: [55, 56], 45: [64],
        59: [60, 68, 69], 60: [68, 69], 61: [62, 78, 80], 62: [78, 80], 63: [65, 79, 81],
        65: [79, 81], 66: [67, 68, 70], 67: [71, 74, 75], 68: [72, 73, 121, 122],
        80: [82, 84, 86, 145], 81: [83, 85, 87, 119, 120], 82: [88], 83: [89],
        88: [90, 92, 94, 96, 98], 89: [91, 93, 95, 97, 99], 108: [112, 113, 114],
        117: [124], 118: [125], 119: [126], 120: [127], 121: [128], 122: [129],
        138: [147], 139: [146], 140: [148], 141: [149], 142: [150], 143: [152], 144: [151],
    },
}


def cases():
    # expectedPair is only a test oracle. The driver target deliberately goes
    # past contact. No collision coordinate or trajectory is bundled.
    return [
        dict(key="grip", title="多闭环夹爪", sample=GRIP, driver=23, start=-40, target=25,
             sha="d5b0d02cabf89cfb684d08bde91e0fa8923889ce440cd80ffa45dbc2c87b5af9",
             view=[.36, -1.85, .68], up=[0, 0, 1], expectedPair=[4, 20],
             names={4: "左夹爪", 20: "右夹爪"},
             description="从张开的姿态驱动右侧连杆，观察两片夹爪的尖端何时相碰。"),
        dict(key="lever", title="双臂剪切机", sample=LEVER, driver=5, start=0, target=-55,
             sha="7131ad8284c8423728a6c272dedeecff98170270ec64845d0d3332bfc8370645",
             view=[.35, .56, 1.7], up=[0, 1, 0], expectedPair=[2, 8],
             names={2: "工作台", 8: "刀架"},
             description="压下手柄，双臂带动刀架靠近工作台。刀刃与工作台原有的贴合已排除。"),
        dict(key="pedal", title="脚踏桶提手", sample=PEDAL, driver=20, start=24, target=-24,
             sha="e814111958087b84bbf75193d69dafd21bc8c894a782b8581fbbda4bcaf9984c",
             view=[.63, .42, 1.3], up=[0, 1, 0], expectedPair=[21, 23], shell=[18, 19, 23],
             names={21: "提手握把", 23: "翻盖"},
             description="保持桶盖关闭，提起内桶的金属提梁。观察握把与盖板下沿的间隙。"),
        dict(key="engine", title="多缸曲轴", sample=ENGINE, driver=9, start=0, target=360,
             sha="84f4ed9a89229fc659ee3c7c067e99257c28eaf9568221bd88c58eab53da3f30",
             view=[1.18, .36, 1.56], up=[0, 1, 0], shell=[30, 31], expectedPair=[1, 153],
             names={1: "活塞", 14: "曲轴", 31: "上机壳", 80: "连杆", 88: "滑杆"},
             description="橙色曲轴通过青色连杆带动蓝色滑杆，黄色活塞沿竖直方向往复 70 mm。"
                         "本例为滑杆补充了竖直导向，只驱动这一缸。可安装挡块测试截停。"),
    ]


def parts(folder, source, mapping, names):
    """Merge visible OBJ bodies per occurrence in its initial solver frame."""
    ids = {key: occ["id"] for key, occ in mapping["occurrences"].items()}
    _, axes = occurrence_frames(source, ids)
    meshes = []
    for key, occ in source["occurrences"].items():
        if not occ["is_visible"]:
            continue
        entity = ids[key]
        # Fusion's initial rigid3 axes are world-aligned. Express the OBJ in
        # those axes, leaving translation entirely to the solved pose.
        transform = {c + "_axis": xyz(axes[key][:, i]) for i, c in enumerate("xyz")}
        transform["origin"] = xyz(np.zeros(3))
        positions, indices = [], []
        for body, flags in occ.get("bodies", {}).items():
            if not flags["is_visible"]:
                continue
            filename = source["bodies"][body]["obj"]
            if Path(filename).name != filename or not filename.endswith(".obj"):
                raise ValueError("Invalid Gallery OBJ filename")
            data = mesh(folder / filename, dict(transform=transform, center=np.zeros(3)))
            vertices = np.array(data["positions"]).reshape(-1, 3)
            faces = np.array(data["indices"]).reshape(-1, 3)
            a, b, c = vertices[faces].transpose(1, 0, 2)
            valid = np.linalg.norm(np.cross(b-a, c-a), axis=1) > 0
            if not np.all(np.isfinite(vertices)) or not np.any(valid):
                raise ValueError(f"Invalid mesh for entity {entity}")
            indices.extend((faces[valid] + len(positions) // 3).ravel().tolist())
            positions.extend(data["positions"])
        if indices:  # The shear has one assembly node with no geometry.
            meshes.append(dict(entity=entity, name=names.get(entity, occ["name"]),
                               positions=positions, indices=indices))
    return meshes


def set_start(pkg, model, driver, angle):
    """Open the gripper / lower the handle with the same WASM as the page."""
    script = """
        import {readFileSync} from 'node:fs';
        import {initSync, MotionSession} from './ansatz_wasm.js';
        initSync({module:readFileSync('ansatz_wasm_bg.wasm')});
        const {input,driver,angle} = JSON.parse(readFileSync(0,'utf8'));
        const session = new MotionSession(input);
        const step = session.drive(driver, angle);
        if (!step.ok || !step.result.reached) throw Error('Could not solve initial pose');
        process.stdout.write(JSON.stringify(step.result.report.entities));
    """
    payload = json.dumps(dict(input=model, driver=driver, angle=angle), allow_nan=False).encode()
    entities = subprocess.check_output(["node", "--input-type=module", "-e", script],
                                       cwd=pkg, input=payload, timeout=30)
    model["model"]["entities"] = json.loads(entities)


def guided_crank(scene):
    """Close the active slider-crank in the demo, leaving Gallery data unchanged."""
    request = scene["input"]
    model = request["model"]
    poses = {e["id"]: e["geometry"]["pose"] for e in model["entities"]}
    parts_by_id = {p["entity"]: p for p in scene["parts"]}
    # These two unattached copies were fixed by the adapter. In particular
    # #145 was left behind when its coincident washer #27 followed the rod.
    copies = {64: 22, 145: 27}
    for duplicate, original in copies.items():
        a, b = parts_by_id[duplicate], parts_by_id[original]
        if (a["positions"] != b["positions"] or a["indices"] != b["indices"]
                or poses[duplicate] != poses[original]):
            raise ValueError(f"Review duplicate Gallery occurrence {duplicate}")
    model["entities"] = [e for e in model["entities"] if e["id"] not in copies]
    model["constraints"] = [c for c in model["constraints"]
                            if not (c["kind"]["type"] == "fixed" and c["kind"]["a"] in copies)]
    scene["parts"] = [p for p in scene["parts"] if p["entity"] not in copies]
    scene["exclude"] = [p for p in scene["exclude"] if not copies.keys() & set(p)]

    # Rev9 turns bushing #24, welded to crank #14. #31 is the grounded
    # housing at the world origin. The guide passes through the crosshead
    # pin #82. Both anchors are expressed in their own original body frames.
    def guide_axis(body):
        pin = poses[82]["translation"]
        base = poses[body]["translation"]
        return dict(origin={k: pin[k] - base[k] for k in "xyz"}, direction=dict(x=0, y=1, z=0))

    model["constraints"].append(dict(id=8088, kind=dict(
        type="prismatic", a=31, b=88, a_axis=guide_axis(31), b_axis=guide_axis(88))))
    scene["crank"] = dict(shaft=14, rod=80, slider=88, piston=1, top=poses[1]["translation"]["y"])

    # Optional fixture on the housing. The drive target stays one full turn
    # in both variants. Only mesh contact decides where the piston stops.
    stopped = deepcopy(request)
    stopped["model"]["entities"].append(dict(id=153, geometry=dict(type="rigid3", pose=poses[31])))
    stopped["welds"].append([31, 153])
    positions = [c for z in (-1.5, 1.5) for y in (16.25, 19.75) for x in (-3.35, -1.80)
                 for c in (x, y, z)]
    indices = [0, 3, 1, 0, 2, 3, 4, 5, 7, 4, 7, 6, 0, 5, 4, 0, 1, 5,
               2, 7, 3, 2, 6, 7, 0, 6, 2, 0, 4, 6, 1, 7, 5, 1, 3, 7]
    scene["withStop"] = dict(
        input=stopped, part=dict(entity=153, name="测试挡块", positions=positions, indices=indices),
        description="红色挡块是装在上机壳上的测试件。曲轴继续驱动活塞下行，达到设定间隙后自动截停。"
                    "反向退回可脱离挡块，卸下挡块可运转整周。")


def scene(spec, pkg):
    spec = spec.copy()
    sample = spec["sample"]
    folder = MODELS / sample
    raw = (folder / "assembly.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != spec.pop("sha"):
        raise ValueError(f"Review the mesh exclusions for modified assembly {sample}")
    source = json.loads(raw)
    mapping = convert(sample, source)
    meshes = parts(folder, source, mapping, spec.pop("names"))
    model = tracking_input(mapping)
    for field in ("start", "target"):
        spec[field] = math.radians(spec[field])
    if spec["start"]:
        set_start(pkg, model, spec["driver"], spec["start"])
    exclude = [[i, j] for i, partners in INITIAL_CONTACTS[sample].items() for j in partners]
    result = dict(spec, input=model, parts=meshes, exclude=exclude, clearance=.001, channel=None, unit="rad")
    if sample == ENGINE:
        guided_crank(result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pkg", type=Path, default=ROOT / "crates/ansatz-wasm/pkg-web")
    args = parser.parse_args()
    pkg = args.pkg.resolve()
    examples = [scene(spec, pkg) for spec in cases()]
    OUT.mkdir(parents=True, exist_ok=True)
    output = OUT / "mesh.html"
    build_page(pkg, dict(examples=examples), output, entry="mesh_lab")
    print(output)


if __name__ == "__main__":
    main()
