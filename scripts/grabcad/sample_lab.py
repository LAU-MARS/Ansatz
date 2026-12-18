"""Build the HTTP replay gallery from local plans and their STEP verification reports."""

import argparse
import csv
import json
from hashlib import sha256
from html import escape
from pathlib import Path
import shutil

from run import ROOT, bundle
from station_clips import attach

SAMPLE = ROOT / "local-data/grabcad/sample20"
OUTPUT = ROOT / "target/grabcad-lab"

# These are presentation choices for the numbered STEP files. Poses stay in
# their original world frame. The default view has Z up.
Y, Z = (0, 1, 0), (0, 0, 1)
VIEWS = {
    "01": ((1.2, -1.35, 1.5), Z),
    "03": ((2.2, -1.35, 1.1), Z),
    "04": ((-.50, -.82, .47), Y),
    "09": ((1, 1.5, .8), Z),
    "10": ((.58, -1.25, 1.3), (-.8, 0, -.6)),
    "11": ((.36, .47, 1.6), Y),
    "12": ((1.15, 1.4, .82), Z),
    "13": ((1.65, .95, -1.05), Y),
    "15": ((1, .74, 1.5), Y),
    "16": ((1.05, -1, 1.6), (0, -1, 0)),
    "19": ((-.75, .55, 1.55), Y),
}
COLORS = ["#688da5", "#7daea9", "#a4b9c7", "#548295", "#8ea3b9", "#729498"]


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def direction(axis):
    for k, v in enumerate(axis):
        if abs(v) == 1:
            return ("+" if v > 0 else "−") + "XYZ"[k] + " 轴"
    return "斜轴 (" + ", ".join(f"{v:.3f}" for v in axis) + ")"


def motion(step, test, parts):
    ids = step["ids"]
    title = parts[ids[0]]["name"] if len(ids) == 1 else f"{len(ids)} 件子装配"
    def detail(sign):
        path = direction([x * sign for x in step["axis"]])
        return f"沿 {path} 移动 {step['distance']:.2f} mm。"

    frames = [dict(t=t, poses=[dict(id=i, translation=delta, rotation=[0, 0, 0]) for i in ids])
              for t, delta in enumerate(([0, 0, 0], step["offset"]))]
    probes = [f for pair in test["pairs"] for f in pair["frames"]]
    uncertain = sum(p["status"] != "clear" for p in probes)
    evidence = "直线扫掠"
    if step["fits"]:
        evidence += f"，另有 {len(step['fits'])} 对用 STEP 分隔面复核"
    if step["supports"]:
        evidence += "，贴面沿法向分离"
    if len(ids) > 1:
        evidence += "。组内保持原位，成员为 " + "、".join(f"#{i}" for i in ids)
    if not probes:
        phase = "与剩余件的包围盒无持续交叠"
    elif uncertain:
        phase = f"贴面求交有 {uncertain} 次警告。移出 0.001 mm 后复查通过"
    else:
        phase = f"实体抽查 {len(probes)} 次，未检出新增重叠"
    return dict(id=ids[0], ids=ids, label="拆下" + title, assembly_label="装入" + title,
                detail=detail(1), assembly_detail=detail(-1), evidence=evidence,
                phase=phase, blockers=[], duration_ms=1000, frames=frames)


def inspection(i, parts, plan, pairs, group):
    others = {j for (a, b) in pairs for j in (a, b) if i in (a, b) and j != i}
    stop = plan["stops"].get(str(i))
    if others:
        j = min(others)
        pair = pairs[min(i, j), max(i, j)]
        if pair["status"] == "overlap":
            kind = "初始重叠"
            evidence = f"与 #{j} 的初始交集约为 {pair['volume_mm3']:.5g} mm³"
        elif pair["status"] == "witness":
            kind = "初始重叠"
            evidence = f"在本件与 #{j} 内部找到同一点，距最近边界约 {min(pair['depth_mm']):.3g} mm"
        else:
            kind = "待核实"
            evidence = f"与 #{j} 的 STEP 求交结果存疑，保留两件的相对位置"
        blockers = sorted(others)
    elif stop:
        kind = "受阻"
        blockers = stop["blockers"]
        evidence = f"已检查 {plan['axes']*2} 个方向。沿 {direction(stop['axis'])} 的阻挡件较少"
    else:
        kind = "成组"
        blockers = [j for j in group if j != i]
        evidence = "只找到整体移出路径，仍需单独验证组内的拆卸顺序"
    if group:
        detail = f"随 {len(group)} 件子装配一起移出。组内相对位置保持不变。"
    else:
        detail = "保留在固定件一侧，未找到可接受的移出路径。"
    return dict(id=i, label=f"#{i}  {parts[i]['name']}", detail=detail, kind=kind,
                evidence=evidence, blockers=blockers, phase="橙色为所选件，红色为相关件")


def sample(row, source, labels):
    code = row["id"]
    plan_path = SAMPLE / "plans" / f"{code}.json"
    plan = read(plan_path)
    check = read(SAMPLE / "checks" / f"{code}.json")
    if (check["plan_sha256"] != sha256(plan_path.read_bytes()).hexdigest()
            or check["sha256"] != plan["sha256"]):
        raise ValueError(f"{code}: stale verification report")
    if (plan["witnesses"] != read(SAMPLE / "witness" / f"{code}.json")
            or check["invalid_parts"] or check["step_count"] != len(plan["steps"])):
        raise ValueError(f"{code}: incomplete checks or changed contact evidence")
    # A separating support plane and departure test must independently
    # cover every coplanar pair flagged by the CAD kernel.
    for step, test in zip(plan["steps"], check["steps"], strict=True):
        if test["ids"] != step["ids"] or test["offset"] != step["offset"]:
            raise ValueError(f"{code}: inconsistent path check")
        for pair in test["pairs"]:
            if len(pair["frames"]) < 3:
                raise ValueError(f"{code}: missing intermediate poses")
            for frame in pair["frames"]:
                if frame["status"] == "clear":
                    continue
                if (frame["status"] != "uncertain" or frame["volume_mm3"] != 0
                        or [pair["a"], pair["b"]] not in step["supports"]
                        or pair.get("departure", {}).get("status") != "clear"):
                    raise ValueError(f"{code}: unresolved path check {pair}")
    base = plan["fixed"]
    parts = {}
    for p in read(SAMPLE / "parts" / f"{code}.json"):
        i = p["id"]
        pivot = [(x + y) / 2 for x, y in zip(p["min"], p["max"], strict=True)]
        parts[i] = dict(id=i, pivot=pivot, name=labels.get(str(i), f"零件 {i}"),
                        color="#425f75" if i == base else COLORS[(i-1) % len(COLORS)])
    steps = [motion(s, t, parts) for s, t in zip(plan["steps"], check["steps"], strict=True)]
    moved = [i for s in steps for i in s["ids"]]
    if sorted([base, *moved, *plan["blocked"]]) != sorted(parts):
        raise ValueError(f"{code}: expected every instance exactly once")
    groups = {i: s["ids"] for s in steps if len(s["ids"]) > 1 for i in s["ids"]}
    audit = read(SAMPLE / "audit" / f"{code}.json")
    pairs = {(p["a"], p["b"]): p for p in audit["pairs"] if p["status"] != "clear"}
    pairs.update({(p["a"], p["b"]): dict(p, status="witness") for p in plan["witnesses"]})
    initial_warnings = sum(p["status"] == "uncertain" for p in pairs.values())
    for step in plan["steps"]:
        for a, b in step["supports"]:
            pairs.pop((min(a, b), max(a, b)), None)
    issues = [inspection(i, parts, plan, pairs, groups.get(i))
              for i in sorted(set(groups).union(plan["blocked"]))]
    single = len(moved) - len(groups)
    overlap = sum(p["status"] in ("overlap", "witness") for p in pairs.values())
    warnings = len(pairs) - overlap
    note = (f"初始重叠 {overlap} 对，待核实 {warnings} 对。" if pairs else "初检未发现实体重叠。")
    if initial_warnings > warnings:
        note += f"另有 {initial_warnings-warnings} 对贴面警告，沿法向分离。"
    if plan["open_shells"]:
        note += f"{len(plan['open_shells'])} 件网格有缝，补查扫掠包围盒。"
    note += "仅验证刚体平移，未模拟旋拧、变形或施力。"
    camera, up = VIEWS.get(code, ((1.1, -1.7, 1.1), Z))
    description = f"固定{parts[base]['name']}。单独移出 {single} 件，成组移出 {len(groups)} 件，剩余 {len(plan['blocked'])} 件。"
    return dict(id=code, title=f"{code} · {row['name']}", source=source or "GrabCAD",
                camera=camera, up=up, mesh=f"meshes/{code}.bin", digest=plan["mesh_sha256"],
                parts=list(parts.values()), steps=steps, issues=issues, description=description,
                note=note, single=single, grouped=len(groups), overlap=overlap, warnings=initial_warnings)


def gallery(cases, output):
    rows, cards = [], []
    for case in cases:
        code = case["id"]
        total = len(case["parts"]) - 1
        single, grouped = case["single"], case["grouped"]
        moved = single + grouped
        state = ("逐件完成" if single == total else "含组移出全部" if moved == total
                 else "部分移出" if moved else "起步受阻")
        rows.append([code, case["title"], total, single, grouped, total-moved, case["overlap"],
                     case["warnings"], state, case.get("resolved", 0), case.get("relief", {}).get("resolved", "")])
        links = "".join(f'<a href="{f}/{code}.json">{title}</a>' for f, title in
                        [("plans", "规划"), ("audit", "初检"), ("witness", "内点"), ("checks", "路径抽查")])
        station = ""
        if case.get("secondary"):
            links += f'<a href="subassembly/{code}.json">组内复核</a>'
            if code in ("07", "08", "10", "14", "16"):
                links += f'<a href="threads/{code}.json">配合与包络</a>'
            if code == "16":
                links += '<a href="threads/bushings.json">导套检查</a>'
            station = f'<p class="station">原件组内再分离 {case["resolved"]} / {grouped} 件</p>'
        if "relief" in case:
            first = next(s for s in case["relief"]["steps"] if "station" in s)
            station += (f'<a class="relief" href="./?case={code}&amp;relief=1&amp;move={first["id"]}">'
                        f'让位副本 · 组内分离 {case["relief"]["resolved"]} / {grouped} 件 ↗</a>')
        cards.append(f"""<article data-s="{state}">
<div class="head"><strong>{state}</strong><span>{total + 1} 件</span></div>
<a href="./?case={code}"><img src="previews/{code}.png" alt="{escape(case['title'])}" width="800" height="600"></a>
<h2>{escape(case['title'])}</h2>
<div class="meter"><i style="width:{100*single/total:.3f}%"></i><i style="width:{100*grouped/total:.3f}%;background:#c78a3b"></i></div>
<p>单件 {single}　成组 {grouped}　剩余 {total-moved}</p>{station}
<details><summary>检查记录</summary><p>{case['note']}</p><div class="links">{links}</div></details>
<div class="foot"><a href="./?case={code}">查看装拆</a><a download href="step/{code}.step">↓ STEP</a></div></article>""")
    with (output / "results.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["编号", "样本", "活动件", "单独移出", "成组移出件数", "剩余", "初始重叠对", "初检存疑对", "状态", "原件组内再分离", "副本组内分离总数"])
        writer.writerows(rows)
    buttons = "".join(f'<button aria-pressed="{str(s=="全部").lower()}" data-s="{s}">{s}　'
                      f'{sum(s=="全部" or r[8]==s for r in rows)}</button>'
                      for s in ["全部", "逐件完成", "含组移出全部", "部分移出", "起步受阻"])
    archive = SAMPLE.parent / "GrabCAD-20-STEP.zip"
    download = ""
    if archive.exists():
        shutil.copyfile(archive, output / archive.name)
        download = '<a href="GrabCAD-20-STEP.zip" download>STEP 合集与旧版报告</a>'
    style = (Path(__file__).with_name("gallery.css")).read_text(encoding="utf-8")
    alternative = sum(r[10] if r[10] != "" else r[9] for r in rows)
    page = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GrabCAD 装配样本 · Ansatz</title><style>{style}</style><main>
<header><div><small>ANSATZ　/　装拆实验室</small><h1>GrabCAD 装配样本</h1></div>
<div>{download}<a href="manifest.csv">来源</a><a href="results.csv">结果表</a></div></header>
<p>共 {sum(r[2] for r in rows)} 个活动件。其中 <b>{sum(r[3] for r in rows)} 件单独移出</b>，
{sum(r[4] for r in rows)} 件随子装配移出。离座后，<b>原件可再分离 {sum(r[9] for r in rows)} 件</b>。
若对 {sum("relief" in c for c in cases)} 个样本改用让位副本，组内可分离总数为 {alternative} 件。两种结果不相加。</p>
<nav>{buttons}</nav><section>{''.join(cards)}</section>
<footer>按原始 STEP 几何，固定每个样本中体积最大的一件。绿色表示单独移出，橙色表示成组移出。
组内回放在独立工位进行。旋拧使用假设导程，未验证真实牙型、工具可达性及受力。起步受阻只表示候选路径均未通过。</footer></main>
<script>document.querySelectorAll('button').forEach(b=>b.onclick=()=>{{
document.querySelectorAll('button').forEach(x=>x.setAttribute('aria-pressed',String(x===b)))
document.querySelectorAll('article').forEach(a=>a.hidden=b.dataset.s!=='全部'&&a.dataset.s!==b.dataset.s)
}})</script></html>"""
    (output / "gallery.html").write_text(page, encoding="utf-8")


def build(output, deps):
    with (SAMPLE / "results.csv").open(encoding="utf-8-sig") as file:
        results = list(csv.DictReader(file))
    sources = {i["id"]: i["detail_url"] for i in read(SAMPLE / "manifest.json")["items"]}
    names = SAMPLE / "labels.json"
    labels = read(names) if names.exists() else {}
    cases = [sample(r, sources[r["id"]], labels.get(r["id"], {})) for r in results]
    for case in cases:
        attach(case)
        path = output / case["mesh"]
        if not path.is_file() or sha256(path.read_bytes()).hexdigest() != case["digest"]:
            raise FileNotFoundError(f"Export display meshes first: {path}")
    for folder in ("step", "parts", "previews", "plans", "checks", "audit", "witness", "subassembly", "threads"):
        shutil.copytree(SAMPLE / folder, output / folder, dirs_exist_ok=True)
    for name in ("overview.png", "manifest.csv"):
        shutil.copyfile(SAMPLE / name, output / name)
    gallery(cases, output)
    bundle(cases, output / "index.html", deps, credit="GrabCAD models and authors: see manifest.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--deps", type=Path, default=ROOT / "target/fusion360/deps/node_modules")
    args = parser.parse_args()
    build(args.output, args.deps.resolve())
