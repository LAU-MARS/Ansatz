"""Package Fusion 360 Gallery assemblies as Ansatz TrackingInput problems.

Reads the verified volumes from download_assembly.py. Every assembly is listed
in assemblies.jsonl, including the ones that cannot test a solver, with the
reason. Runnable ones get models/<volume>/<id>/tracking.json, accepted as is by
`ansatz-cli track` and the WASM MotionSession, plus meta.json.

Reference answers never come from Ansatz. The exported placement is the known
solution and DOF is the rank computed by bench_check.Checker. What a particular
solver build achieved is written separately to baseline/.

No meshes and no user-written names are exported. The result is a modification
of the Gallery dataset, for non-commercial research only (see LICENSE.md).
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

if __name__ in ("__main__", "__mp_main__"):
    for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[name] = "1"

import numpy as np

from bench import DATA, GEOMETRY_TOL, ROOT
from bench_check import Checker, distance, poses
from bench_tracking import representatives, tracking_input
from bench_volumes import probe
from fusion_adapter import convert, groups, joint_type, records

REPO = "hikane6/ansatz-fusion360-10k"
BASE = f"https://www.modelscope.cn/datasets/{REPO}/resolve/master/"
SOURCE = "https://github.com/AutodeskAILab/Fusion360GalleryDataset"
RUNNABLE = ("motion", "limit_reject", "rigid")
REASONS = {"no_joints": "没有显式关节，只有零件和摆放位置",
           "unmapped_limits": "启用了尚不能可靠换算的多轴限位",
           "conversion_error": "关节两端都缺少零件引用"}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def encode(value):
    return (json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
            + "\n").encode("utf-8")


def outside_limits(scene):
    return [j["id"] for j in scene["joints"] if not j["internal"]
            and ((j["min"] is not None and j["min"] > 1e-9)
                 or (j["max"] is not None and j["max"] < -1e-9))]


def loops(check):
    """Independent closed circuits, counting all fixed bodies as one ground."""
    edges = [tuple(0 if i in check.fixed else i for i in (a, b)) for _, a, b, _, _ in check.joints]
    nodes = {i for edge in edges for i in edge}
    return len(edges) - len(nodes) + len(set(groups(nodes, edges).values()))


def metadata(scene, check, row):
    joints = []
    for j in scene["joints"]:
        item = dict(id=j["id"], type=j["type"], a=j["a"], b=j["b"], internal=j["internal"],
                    coordinates=j["coordinates"] or (
                        [{"revolute": "rotation", "prismatic": "slide"}[j["type"]]] if j["drivable"] else []),
                    named=bool(j["coordinates"]), min=j["min"], max=j["max"])
        if "limitSource" in j:
            item["limitMethod"] = j["limitSource"]["method"]
        if j.get("coordinateLimits"):
            item["coordinateLimits"] = {k: dict(min=v["min"], max=v["max"])
                                        for k, v in j["coordinateLimits"].items()}
        joints.append(item)
    return dict(id=row["id"], volume=row["volume"], suite=row["suite"], units="cm", angle="rad",
                sourceSha256=row["sourceSha256"],
                parts=[dict(id=o["id"], occurrence=key, group=o["group"])
                       for key, o in scene["occurrences"].items()],
                joints=joints,
                reference=dict(pose="initial entity poses in tracking.json", dof=row["dof"],
                               dofMethod="independent velocity rank at the exported placement"),
                assumptions=dict(groundedBySource=scene["grounded"], groundedByAdapter=scene["references"],
                                 heldContext=scene["context"], assumedZeroLimits=row["assumedZeroLimits"],
                                 virtualCarriages=row["virtualCarriages"],
                                 geometryMismatches=[{k: v for k, v in i.items() if k != "name"}
                                                     for i in scene["sourceIssues"]]))


def package(job):
    volumes, out, number, sample, expected = job
    data = (volumes / number / sample / "assembly.json").read_bytes()
    if sha(data) != expected:
        raise ValueError(f"metadata differs from verified inventory: {number}/{sample}")
    source = json.loads(data)
    types = Counter(joint_type(j) for j in records(source))
    row = dict(id=sample, volume=number, suite="excluded", reason=None, bodies=len(source["occurrences"]),
               groups=None, joints=sum(types.values()) - types["Rigid"], rigidJoints=types["Rigid"],
               kinds="", loops=None, dof=None, coordinates=None, limits=None, groundedByAdapter=None,
               assumedZeroLimits=None, virtualCarriages=None, geometryMismatches=None,
               sourceSha256=expected, path=None, bytes=None, sha256=None)
    if not types:
        return dict(row, reason="no_joints")
    try:
        scene = convert(sample, source)
    except ValueError:
        return dict(row, reason="conversion_error")
    if any(j.get("unmappedLimits") for j in scene["joints"]):
        return dict(row, reason="unmapped_limits")
    check = Checker(scene)
    model = tracking_input(scene)
    row.update(suite="rigid" if not row["joints"] else "limit_reject" if outside_limits(scene) else "motion",
               groups=len(scene["model"]["entities"]),
               kinds=",".join(sorted({j["type"] for j in scene["joints"]})), loops=loops(check),
               dof=check.mobility(),
               coordinates=sum(len(j["coordinates"]) or int(j["drivable"]) for j in scene["joints"]),
               limits=len(model["limits"]), groundedByAdapter=len(scene["references"]),
               assumedZeroLimits=sum(j.get("limitSource", {}).get("method") == "assumed_zero"
                                     for j in scene["joints"]),
               virtualCarriages=len(scene["rawModel"]["entities"]) - len(scene["occurrences"]),
               geometryMismatches=len(scene["sourceIssues"]))
    payload = encode(model)
    folder = out / "models" / number / sample
    folder.mkdir(parents=True)
    (folder / "tracking.json").write_bytes(payload)
    (folder / "meta.json").write_bytes(encode(metadata(scene, check, row)))
    return dict(row, path=(folder / "tracking.json").relative_to(out).as_posix(),
                bytes=len(payload), sha256=sha(payload))


def snapshot(cli, timeout, scene, payload, dof):
    """Compile the published bytes. The solver must keep the exported placement."""
    run = subprocess.run([cli, "track", "--snapshot"], input=payload, capture_output=True, timeout=timeout)
    if run.returncode == 2:
        return dict(snapshot="rejected", error=json.loads(run.stderr)["kind"])
    report = json.loads(run.stdout)
    if report["outcome"] != "converged":
        return dict(snapshot=report["outcome"])
    raw, current = poses(scene["rawModel"]["entities"]), poses(report["entities"])
    if raw.keys() != current.keys():
        return dict(snapshot="wrong_bodies")
    check = Checker(scene)
    cm, rad, hits = check.verify(representatives(check, current))
    moved = max(map(float, distance(raw, current)))
    result = dict(maxErrorCm=cm, maxErrorRad=rad, moved=moved, dof=report["dof_remaining"])
    good = max(cm, rad) <= GEOMETRY_TOL and not hits
    return dict(result, snapshot="geometry" if not good else "dof_mismatch"
                if report["dof_remaining"] != dof else "moved" if moved > GEOMETRY_TOL else "passed")


def measure(job):
    """Baseline for one build. Reads the packaged file, not the in-memory model."""
    volumes, out, row, cli, timeout = job
    result = dict(id=row["id"], volume=row["volume"], suite=row["suite"])
    payload = (out / row["path"]).read_bytes()
    if sha(payload) != row["sha256"]:
        raise ValueError(f"packaged file changed: {row['path']}")
    source = json.loads((volumes / row["volume"] / row["id"] / "assembly.json").read_bytes())
    try:
        result.update(snapshot(cli, timeout, convert(row["id"], source), payload, row["dof"]))
    except subprocess.TimeoutExpired:
        result["snapshot"] = "timeout"
    if row["suite"] == "motion":
        motion = probe((volumes, row["volume"], row["id"], row["sourceSha256"], cli, timeout))
        result["motion"] = motion["status"]
        for key in ("driver", "coordinate", "stopped", "detail"):
            if motion.get(key) is not None:
                result[key] = motion[key]
    return result


def mark_duplicates(rows):
    """Point repeated problems at the first assembly with the same input bytes."""
    first = {}
    for r in rows:
        r["duplicateOf"] = None
        if r["sha256"]:
            original = first.setdefault(r["sha256"], r["id"])
            if original != r["id"]:
                r["duplicateOf"] = original


def expected(row, result):
    """Whether the build did what the source data calls for."""
    if row["suite"] == "limit_reject":
        return result["snapshot"] == "rejected"
    return result["snapshot"] == "passed" and result.get("motion", "passed") in (
        "passed", "blocked_limit", "blocked_geometry", "blocked_active", "locked_coordinate")


def card(rows, results, build):
    suites = Counter(r["suite"] for r in rows)
    reasons = Counter(r["reason"] for r in rows if r["reason"])
    motion = [r for r in rows if r["suite"] == "motion"]
    kinds = Counter(k for r in motion for k in r["kinds"].split(","))
    by_id = {r["id"]: r for r in results}
    good = {s: sum(expected(r, by_id[r["id"]]) for r in rows if r["suite"] == s) for s in RUNNABLE}
    status = Counter(r["motion"] for r in results if "motion" in r)
    dof = np.array([r["dof"] for r in motion])
    bodies = np.array([r["bodies"] for r in motion])
    return "\n".join([
        "---", "license: other", "license_name: fusion-360-gallery-dataset-license",
        "license_link: LICENSE.md", "language:", "- zh", "tags:", "- cad", "- assembly",
        "- geometric-constraint-solving", "configs:", "- config_name: default", "  data_files:",
        "  - split: train", "    path: assemblies.jsonl", "---",
        "# Ansatz Fusion 360 · 真实装配求解题集", "",
        f"由 [Fusion 360 Gallery Dataset]({SOURCE}) 的 Assembly a1.0.0 **修改而来的子集**，并非原数据集。"
        "每题是一个可直接交给 [Ansatz](https://github.com/LAU-MARS/Ansatz) 求解的三维装配，用来检验几何约束求解器。", "",
        "**仅限非商业研究。** 使用和再分发须遵守 [LICENSE.md](LICENSE.md)，并对下游施加同样限制。"
        f"完整原始数据请从[官方仓库]({SOURCE})获取。", "",
        "## 内容", "",
        f"原数据共 {len(rows):,} 个装配，全部列在 `assemblies.jsonl`，其中 "
        f"**{sum(suites[s] for s in RUNNABLE):,} 个生成了题目**。", "",
        "| suite | 数量 | 用途 |", "|---|---:|---|",
        f"| `motion` | {suites['motion']:,} | 含活动关节，检验求解、自由度和连续运动 |",
        f"| `rigid` | {suites['rigid']:,} | 只有刚性连接，检验导入与刚接合并，难度低 |",
        f"| `limit_reject` | {suites['limit_reject']:,} | 换算后的初始位置已越限，求解器应当拒绝 |",
        f"| `excluded` | {suites['excluded']:,} | 不出题，只在索引中注明原因 |", "",
        "排除原因：" + "；".join(f"{REASONS[k]}（`{k}`）{n:,} 个" for k, n in reasons.most_common()) + "。", "",
        f"`motion` 每题零件数中位数 {np.median(bodies):.0f}、最多 {bodies.max()}，自由度中位数 "
        f"{np.median(dof):.0f}、最多 {dof.max()}，{sum(r['loops'] > 0 for r in motion):,} 题含闭环，共 "
        f"{sum(r['coordinates'] for r in motion):,} 个候选驱动坐标（受其他关节约束时可能锁定）。各关节类型出现的题数："
        + "、".join(f"`{k}` {n}" for k, n in kinds.most_common()) + "。", "",
        "## 文件", "",
        "| 路径 | 说明 |", "|---|---|",
        "| `assemblies.jsonl` | 每个装配一行的平铺表，含分类、规模、自由度、文件路径和 SHA-256 |",
        "| `index.json` | 只含可运行题目的机器索引，下载地址为 `baseUrl + files.*.path` |",
        "| `models/<卷>/<id>/tracking.json` | 题目，符合 Ansatz 的 `TrackingInput` Schema |",
        "| `models/<卷>/<id>/meta.json` | 零件与原始 occurrence 的对应、关节、参考答案和转换假设 |",
        "| `baseline/*.jsonl` | 指定 Ansatz 版本的实测成绩，不是标准答案 |", "",
        "长度单位 **cm**，角度单位 rad，沿用原数据。所有限位以导出位置为零点。", "",
        "## 使用", "", "```sh",
        "ansatz-cli track --snapshot < tracking.json          # 装配、求解并报告自由度",
        "ansatz-cli track --drive 1=0.0873 --drive 1=0 < tracking.json   # 关节 1 转 5° 再回零", "```", "",
        "```js", "const { MotionSession } = require('ansatz-wasm')   // 0.5.0 起",
        "const session = new MotionSession(tracking)",
        "session.drive(jointId, target)                      // meta.json 中 named 为 false",
        "session.driveCoordinate(jointId, 'slide', target)   // named 为 true", "session.free()", "```", "",
        "```python", "from modelscope.msdatasets import MsDataset",
        f"table = MsDataset.load('{REPO}', split='train')   # 索引表，按 path 下载题目", "```", "",
        "## 参考答案与假设", "",
        "- **位姿**：题目里的初始位姿就是设计者导出的装配位置，是一个已知解，但欠约束装配的解不唯一。",
        "- **自由度**：由独立的 Python 检查器按瞬时速度矩阵的秩计算，只代表导出位置附近的局部值。",
        "- **固定件**：源数据没有接地的机构，由转换器选一个参考件固定，记在 `groundedByAdapter`。",
        "- **限位零点**：`assumedZeroLimits` 大于 0 的题缺少换算依据，把导出位置当作零位。",
        "- **销槽副**：拆成移动副加转动副，中间加一个虚拟滑块，记在 `virtualCarriages`。",
        "- **几何偏差**：`geometryMismatches` 大于 0 的题，源数据两端的关节坐标系不完全重合。",
        f"- **重复题**：{sum(bool(r['duplicateOf']) for r in rows)} 题的输入与另一题逐字节相同，"
        "记在 `duplicateOf`，统计时可去重。",
        "- 转换结果未在 Fusion 360 中逐件核对，也不含接触、碰撞和动力学信息。", "",
        "## 基线", "",
        f"Ansatz {build['version']}（`{build['commit']}`）。`motion` 先检查初始求解，再选一个默认驱动做短往返（最多 5° 或 1 mm）。", "",
        "| suite | 符合预期 | 总数 |", "|---|---:|---:|",
        *[f"| `{s}` | {good[s]:,} | {suites[s]:,} |" for s in RUNNABLE], "",
        "短往返结果：" + "、".join(f"`{k}` {n}" for k, n in status.most_common()) + "。"
        "`blocked_*` 和 `locked_coordinate` 表示停步有独立证据，计为符合预期，但不等于完成往返。"
        "`range_unresolved` 是默认驱动没有可用行程，未做往返；`unverified_stop` 是停步原因未获独立证实。", "",
        "**这不是盲测成绩。** 这批装配在 Ansatz 开发中反复使用过，适合做回归和对比，"
        "不能证明对未见过的模型同样有效。", "",
        "## 重新生成", "", "```sh",
        "python scripts/fusion360/download_assembly.py --extract-to local-data/fusion360/volumes",
        "cargo build --locked --release -p ansatz-cli", "python scripts/fusion360/dataset.py", "```", "",
        "## 引用", "", "请引用原数据集：", "", "```bibtex",
        "@article{willis2021joinable,", "  title={JoinABLe: Learning Bottom-up Assembly of Parametric CAD Joints},",
        "  author={Willis, Karl DD and Jayaraman, Pradeep Kumar and Chu, Hang and Tian, Yunsheng and Li, Yifei"
        " and Grandi, Daniele and Sanghi, Aditya and Tran, Linh and Lambourne, Joseph G and Solar-Lezama, Armando"
        " and Matusik, Wojciech},", "  journal={arXiv preprint arXiv:2111.12772},", "  year={2021}", "}", "```", ""])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--volumes", type=Path, default=DATA / "volumes")
    parser.add_argument("--out", type=Path, default=DATA / "dataset", help="new directory")
    parser.add_argument("--license", type=Path, default=DATA / "gallery/LICENSE.md")
    binary = "ansatz-cli.exe" if os.name == "nt" else "ansatz-cli"
    parser.add_argument("--cli", type=Path, default=ROOT / "target/release" / binary)
    parser.add_argument("--timeout", type=float, default=35.)
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 1))
    args = parser.parse_args()
    if args.workers < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("invalid worker count or timeout")
    if not args.cli.is_file() or not args.license.is_file():
        parser.error("missing CLI or Gallery license")
    inventory = json.loads((args.volumes / "inventory.json").read_bytes())
    if inventory["pending"] or inventory["failed"]:
        parser.error("incomplete Gallery inventory")
    args.out.mkdir(parents=True, exist_ok=False)
    solver = sha(args.cli.read_bytes())
    jobs = [(args.volumes, args.out, number, sample, meta["sha256"])
            for number, volume in sorted(inventory["verified"].items())
            for sample, meta in sorted(volume["samples"].items())]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(package, jobs, chunksize=16))
        print("Packaged", len(rows), dict(Counter(r["suite"] for r in rows)), flush=True)
        runnable = [r for r in rows if r["suite"] in RUNNABLE]
        results = []
        for n, result in enumerate(pool.map(measure, [(args.volumes, args.out, r, args.cli, args.timeout)
                                                      for r in runnable]), 1):
            results.append(result)
            if n % 200 == 0 or n == len(runnable):
                print("Measured", n, "/", len(runnable), flush=True)
    if len({r["id"] for r in rows}) != len(rows):
        raise ValueError("duplicate assembly ID")
    mark_duplicates(rows)
    if sha(args.cli.read_bytes()) != solver:
        raise ValueError("CLI changed during the baseline")

    def output(*command):
        return subprocess.run(command, cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()

    build = dict(version=output(str(args.cli), "--version").split()[-1],
                 commit=output("git", "rev-parse", "--short", "HEAD"))
    (args.out / "assemblies.jsonl").write_bytes(b"".join(map(encode, rows)))
    items = []
    for r in runnable:
        meta = Path(r["path"]).with_name("meta.json").as_posix()
        data = (args.out / meta).read_bytes()
        items.append(dict({k: r[k] for k in ("id", "volume", "suite", "bodies", "groups", "joints", "loops",
                                            "dof", "coordinates", "limits")},
                          kinds=r["kinds"].split(",") if r["kinds"] else [],
                          files=dict(tracking=dict(path=r["path"], bytes=r["bytes"], sha256=r["sha256"]),
                                     metadata=dict(path=meta, bytes=len(data), sha256=sha(data)))))
    (args.out / "index.json").write_bytes(encode(dict(
        schemaVersion=1, format="TrackingInput", solver="ansatz-wasm@" + build["version"], baseUrl=BASE, units="cm",
        angle="rad", license="LICENSE.md", source=SOURCE, items=items)))
    (args.out / "baseline").mkdir()
    (args.out / "baseline" / f"ansatz-{build['version']}-{build['commit']}.jsonl").write_bytes(
        b"".join(map(encode, results)))
    shutil.copyfile(args.license, args.out / "LICENSE.md")
    (args.out / "README.md").write_text(card(rows, results, build), encoding="utf-8", newline="\n")
    by_id = {r["id"]: r for r in results}
    print(json.dumps(dict(
        reasons=Counter(r["reason"] for r in rows if r["reason"]),
        snapshot={s: Counter(r["snapshot"] for r in results if r["suite"] == s) for s in RUNNABLE},
        motion=Counter(r["motion"] for r in results if "motion" in r),
        expected={s: sum(expected(r, by_id[r["id"]]) for r in runnable if r["suite"] == s) for s in RUNNABLE},
        solverSha256=solver, bytes=sum(p.stat().st_size for p in args.out.rglob("*") if p.is_file())), indent=1))


if __name__ == "__main__":
    main()
