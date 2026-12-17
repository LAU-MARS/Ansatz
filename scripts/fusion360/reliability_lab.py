"""Build an offline 3D replay from real Fusion meshes and accepted CLI trace frames.

Use --baseline with the pre-change release binary to compare the same commands.
The available datasets, cached meshes and derived pages are local research data.
"""

import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

if __name__ == "__main__":
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[variable] = "1"

import numpy as np

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, ROOT
from bench_check import Checker, distance, poses, vector
from bench_incremental import check_members
from bench_limit_repair import perturb, snapshot
from bench_tracking import PathChecker, trace, tracking_input
from fusion_adapter import convert, occurrence_frames
from run import EXE, HERE, WORK, mesh, save

OUT = DATA / "lab"
CLI = ROOT / "target/release" / ("ansatz-cli" + EXE)
DEPS = WORK / "deps/node_modules"


def cases():
    return [
        dict(key="drift", number="01", id="21009_907a2a95", volume="00", title="双侧连杆机构",
             tab="回程漂移", driver=1, axis=None, view=[.63, -1.5, .5], up=[0, 0, 1],
             center=[-18.5, 2.5, 17.5], size=[31, 30],
             description="从零位转到 5° 再返回，连续运行 20 圈。点击折线上的任一点，检查那一圈回零时的装配姿态。",
             note="选取 17 号件为参考。隐藏 5 个未连接的刚体组。Cyl29 的源装配端点存在几何偏差。"),
        dict(key="limits", number="02a", id="82401_c5e8a654", volume="06", title="夹紧螺杆",
             tab="圆柱副限位", driver=1, axis="slide", view=[1, .4, .46], up=[0, 0, 1],
             center=[0, 8.75, 2.4], size=[22, 15],
             description="请求螺杆沿轴滑动 60 mm。原始行程为 9.2 至 61 mm，装配位于下界。对照组只移除滑移限位，查看末端姿态有何不同。",
             note="此处保留源圆柱副。螺杆、横销和压头作为刚体组一起移动。源文件未指定导程，滑移与旋转独立，未施加接触约束。"),
        dict(key="repair", number="02b", id="143450_866557c2", volume="10", title="表壳与后盖",
             tab="初始修复", driver=2, axis=None, view=[.70, -1.1, 1.1], up=[0, 0, 1],
             center=[0, -.56, 0], size=[6.5, 6.6],
             description="后盖平移 1 mm 后，用同一内核分别做无界和带限位修复。打开初始轮廓，对照三个独立快照。",
             note="Slider2 的原始上下界均为 20 mm，换算后应锁在装配零位。即使几何误差很小，后盖也可能偏离指定位置。"),
        dict(key="branch", number="03", id="21621_711e1918", volume="00", title="多环伸缩机构",
             tab="奇异位形", driver=1, axis=None, view=[.2, -1.25, .31], up=[0, 0, 1],
             center=[1.12, .5, 4.19], size=[51, 51],
             description="请求转过 90° 再归零。检查驱动过程中的局部自由度，比较去程与回程同为 45° 时，各构件能否回到相同姿态。",
             note="点击图中空心圆定位自由度变化。历史位姿只提供回程初值，每一步都重新求解，并独立复核几何和速度约束矩阵的秩。"),
    ]


def inputs(spec):
    if spec["key"] == "drift":
        half = math.radians(2.5)
        return [0.] + [half, 2 * half, half, 0.] * 20
    if spec["key"] == "limits":
        # Probe beyond the upper bound, so the final command must be rejected.
        return [i / 10 for i in range(52)] + [6.]
    if spec["key"] == "branch":
        return [0., math.pi / 4, math.pi / 2, math.pi / 4, 0.]
    raise ValueError("Unknown motion case")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_data(spec):
    folder = DATA / "volumes"
    inv = json.loads((folder / "inventory.json").read_bytes())["verified"][spec["volume"]]
    path = folder / spec["volume"] / spec["id"] / "assembly.json"
    if digest(path) != inv["samples"][spec["id"]]["sha256"]:
        raise ValueError(f"Gallery metadata mismatch for {path}")
    src = json.loads(path.read_bytes())
    return src, convert(spec["id"], src)


def parts(spec, source, scene, cache, sevenzip):
    """Convert the OBJ vertices to initial body axes. Solver coordinates stay unrounded."""
    sample = spec["id"]
    folder = cache / sample
    names = {b["obj"] for b in source["bodies"].values()}
    if any(not name.endswith(".obj") or Path(name).name != name for name in names):
        raise ValueError("Invalid mesh filename")
    if any(not (folder / name).is_file() for name in names):
        if not sevenzip:
            raise ValueError("Install 7-Zip or supply --seven-zip to extract the Gallery meshes.")
        archive = DATA / "gallery" / f"a1.0.0_{spec['volume']}.7z"
        subprocess.run([str(sevenzip), "x", str(archive), "-o" + str(cache), "-aos", "-bd",
                        "-bso0", "-r", sample + "/*.obj"], check=True)
    ids = {k: v["id"] for k, v in scene["occurrences"].items()}
    positions, rotations = occurrence_frames(source, ids)
    initial = poses(scene["rawModel"]["entities"])
    driver = next(j for j in scene["joints"] if j["id"] == spec["driver"])
    checker = Checker(scene)
    moving = checker.rep[driver["b"]]
    output = []
    for key, occ in source["occurrences"].items():
        entity = ids[key]
        group = checker.rep[entity]
        if not occ["is_visible"] or group in scene["context"]:
            continue
        if not np.allclose(positions[entity], initial[entity][0], rtol=0., atol=1e-9):
            raise ValueError("Mesh and solver frames disagree")
        role = "drive" if group == moving else "base" if group in checker.fixed else "link"
        for body, flags in occ.get("bodies", {}).items():
            if flags["is_visible"]:
                obj = mesh(folder / source["bodies"][body]["obj"], {})
                local = np.array(obj["positions"]).reshape(-1, 3) @ rotations[key].T
                output.append(dict(entity=entity, role=role, indices=obj["indices"],
                                   positions=local.round(6).ravel().tolist()))
    if not any(p["role"] == "drive" for p in output):
        raise ValueError("No visible driven mesh")
    return output


def packed(entities):
    return {e["id"]: [*vector(e["geometry"]["pose"]["translation"]),
                      *e["geometry"]["pose"]["rotation"]["vector"]] for e in entities}


def replay(spec, scene, cli):
    """Audit every stored pose. A rejected trial cannot replace the last accepted pose."""
    checker = Checker(scene) if spec["axis"] else PathChecker(dict(scene, driver=spec["driver"]))
    raw = poses(scene["rawModel"]["entities"])
    previous = raw
    joint, axis = spec["driver"], spec["axis"]
    driver = f"{joint}.{axis}" if axis else joint
    bounds = next(j for j in scene["joints"] if j["id"] == joint).get("coordinateLimits", {}).get(axis)
    targets = inputs(spec)
    paths = trace(cli, 180., dict(scene, driver=driver), targets)
    records, endpoints, checkpoints = [], [], []
    applied, last = 0., None
    changes, seeds = [], 0
    for n, path in enumerate(paths):
        result = path["result"]
        if (result["requested"] != targets[n] or result.get("coordinate") != axis
                or result["steps"] != len(path["frames"])
                or result["reached"] != (result["stopped"] is None)
                or (result["reached"] and result["applied"] != targets[n])):
            raise ValueError("Trace does not match the requested path")
        observed = []
        for step in path["frames"]:
            actual, r = step["applied"], step["report"]
            if not min(applied, targets[n]) <= actual <= max(applied, targets[n]):
                raise ValueError("Non-monotone or out-of-range drive")
            if bounds:
                if (actual < bounds["min"] - GEOMETRY_TOL or actual > bounds["max"] + GEOMETRY_TOL):
                    raise ValueError("Accepted slide exceeds original travel")
            current = poses(r["entities"])
            weld = check_members(checker.start, raw, scene["welds"], current, r["stats"], previous)
            reps = {i: current[i] for i in checker.start}
            if axis:
                linear, angular, hits = checker.verify(reps, joint, actual, axis)
            else:
                checker.check_branches(reps, step["branches"])
                linear, angular, hits = checker.step(reps, actual)
            cm, rad = max(linear, weld["cm"]), max(angular, weld["rad"])
            if r["outcome"] != "converged" or hits or max(cm, rad) > GEOMETRY_TOL:
                raise ValueError(f"Unverified accepted pose in {spec['id']} at step {n}")
            shift, turn = distance(raw, current)
            independent = checker.dof_at(reps) if spec["key"] == "branch" else None
            phase = max(map(abs, checker.phase.values()), default=0.) if not axis else 0.
            if last and last["dof_remaining"] != r["dof_remaining"]:
                observed.append([actual, last["dof_remaining"], r["dof_remaining"]])
                changes.append(len(records))
            records.append(dict(poses=packed(r["entities"]), index=n, input=actual, dof=r["dof_remaining"],
                                independent=independent, returned=bool(max(shift, turn, phase) <= DRIFT_TOL),
                                mm=10 * shift, degrees=math.degrees(turn), cm=cm, rad=rad))
            previous, applied, last = current, actual, r
        if not axis:
            checker.check_phases(result)
        if "mobility_changes" in result and observed != result["mobility_changes"]:
            raise ValueError("Incorrect mobility transition report")
        if not 0 <= result.get("reversal_seeds", 0) <= len(path["frames"]):
            raise ValueError("Unexpected count of accepted reversal seeds")
        seeds += result.get("reversal_seeds", 0)
        if (not records or last != result["report"] or abs(applied - result["applied"]) > GEOMETRY_TOL):
            raise ValueError("Last accepted pose mismatch")
        if result["reached"]:
            endpoints.append(len(records) - 1)
            checkpoints.append(previous)
    if bounds and (result["stopped"] != "joint_limit" or result["blocking_joint"] != joint
                   or result.get("blocking_coordinate") != axis
                   or abs(result["applied"] - bounds["max"]) > GEOMETRY_TOL):
        raise ValueError("Missing cylinder limit stop at the upper bound")
    gap = None
    if spec["key"] == "branch" and len(checkpoints) > 3:
        gap = distance(checkpoints[1], checkpoints[3])[0] * 10
    return dict(sha=digest(cli), frames=records, ends=endpoints, stopped=result["stopped"], gap=gap,
                requested=result["requested"], retries=sum(p["result"]["retries"] for p in paths),
                changes=changes, seeds=seeds if "reversal_seeds" in result else None,
                blockingJoint=result["blocking_joint"], blockingAxis=result.get("blocking_coordinate"))


def repair(scene, cli, cache):
    """Two independent snapshot solves from the same rigid-group perturbation."""
    check = Checker(scene)
    raw = poses(scene["rawModel"]["entities"])
    payload = tracking_input(scene)
    if payload["limits"] != [dict(joint_id=2, min=0., max=0.)]:
        raise ValueError("Expected locked Slider2")
    payload["model"] = perturb(payload["model"], check, 2)
    save(cache / "repair-input.json", payload)
    free = snapshot(cli, dict(payload, limits=[]), 30)
    bounded = snapshot(cli, payload, 30)
    frames = []
    for n, report in enumerate([payload["model"], free, bounded]):
        current = poses(report["entities"])
        reps = {i: current[i] for i in check.start}
        cm, rad, hits = check.verify(reps)
        shift, turn = distance(raw, current)
        value = check.measure(reps, 2, "slide")
        if not n:
            if abs(shift - .1) > GEOMETRY_TOL or cm <= GEOMETRY_TOL:
                raise ValueError("Expected an initial 1 mm perturbation")
        else:
            weld = check_members(check.start, raw, scene["welds"], current, report["stats"])
            cm, rad = max(cm, weld["cm"]), max(rad, weld["rad"])
            if (report["outcome"] != "converged" or max(cm, rad) > GEOMETRY_TOL
                    or report["dof_remaining"] != check.mobility() or hits != ([2] if n == 1 else [])
                    or (n == 2 and report.get("dof_with_locks") != 0)):
                raise ValueError("Snapshot does not demonstrate the Slider2 boundary")
        frames.append(dict(poses=packed(report["entities"]), index=n, input=value,
                           dof=report.get("dof_remaining"), locked=report.get("dof_with_locks"),
                           mm=10 * shift, degrees=math.degrees(turn), cm=cm, rad=rad))
    return dict(sha=digest(cli), frames=frames, ends=[0, 1, 2])


def build(output, cli, baseline, sevenzip, count):
    cache = output / "reliability"
    cache.mkdir(parents=True, exist_ok=True)
    examples = [case for case in cases() if int(case["number"][:2]) <= count]
    for spec in examples:
        src, scene = source_data(spec)
        spec["parts"] = parts(spec, src, scene, cache / "meshes", sevenzip)
        spec["initial"] = packed(scene["rawModel"]["entities"])
        spec["joints"] = len(scene["joints"])
        spec["driverName"] = next(j["name"] for j in scene["joints"] if j["id"] == spec["driver"])
        if spec["key"] == "repair":
            snapshots = repair(scene, cli, cache)
            save(cache / "repair-current.json", snapshots)
            spec["runs"] = dict(current=snapshots)
            print("repair", [float(q["mm"]) for q in snapshots["frames"]], flush=True)
            continue
        spec["targets"] = inputs(spec)
        save(cache / f"{spec['key']}-input.json", tracking_input(scene))
        spec["runs"] = {}
        runs = {"current": (cli, scene)}
        if spec["key"] == "limits":
            control = copy.deepcopy(scene)
            joint = next(j for j in control["joints"] if j["id"] == spec["driver"])
            bounds = joint["coordinateLimits"].pop("slide")
            if abs(bounds["min"]) > GEOMETRY_TOL or abs(bounds["max"] - 5.18) > GEOMETRY_TOL:
                raise ValueError("Unexpected source range for Cyl1")
            spec["upper"] = bounds["max"] * 10
            if tracking_input(control)["limits"]:
                raise ValueError("Expected only one slide limit")
            save(cache / "limits-unbounded-input.json", tracking_input(control))
            runs["baseline"] = cli, control
        elif baseline and digest(baseline) != digest(cli):
            runs["baseline"] = baseline, scene
        for key, (path, motion) in runs.items():
            result = replay(spec, motion, path)
            spec["runs"][key] = result
            save(cache / f"{spec['key']}-{key}.json", result)
            last = result["frames"][-1]
            print(spec["key"], key, len(result["frames"]), result["stopped"],
                  f"final shift {last['mm']:.7g} mm", flush=True)
    return bundle(examples, output)


def bundle(examples, output):
    esbuild = DEPS / "esbuild/bin/esbuild"
    command = ["node", esbuild] if os.name == "nt" else [esbuild]
    script = subprocess.check_output([*command, HERE / "reliability_lab.js", "--bundle",
                                     "--minify", "--format=esm"],
                                     env={**os.environ, "NODE_PATH": str(DEPS)}).decode("utf-8")
    payload = json.dumps(dict(examples=examples, gallery=(output / "index.html").is_file(),
                              helical=(output / "helical.html").is_file()),
                         ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    template = (HERE / "reliability_lab.html").read_text(encoding="utf-8")
    licenses = "\n".join(p.read_text(encoding="utf-8") for p in [DEPS / "three/LICENSE", ROOT / "LICENSE"])
    page = output / "reliability.html"
    page.write_text(template.replace("<!--LICENSE-->", f"<!--\n{licenses}\n-->")
                    .replace("__SCENES__", payload.replace("<", r"\u003c"))
                    .replace("/*BUNDLE*/", script.replace("</script", r"<\/script")), encoding="utf-8")
    return page


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--cli", type=Path, default=CLI)
    parser.add_argument("--baseline", type=Path, help="Optional previous CLI to run on the same drive requests")
    parser.add_argument("--seven-zip", default=shutil.which("7z") or shutil.which("7za") or (
        DEPS / "7zip-bin/win/x64/7za.exe" if os.name == "nt" else None))
    parser.add_argument("--stages", type=int, choices=(1, 2, 3), default=3)
    args = parser.parse_args()
    print(build(args.output, args.cli, args.baseline, args.seven_zip, args.stages))
