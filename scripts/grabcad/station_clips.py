"""Convert accepted station operations to reversible local-coordinate clips."""
from hashlib import sha256
import math

from plan_batch import SAMPLE, read


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def frame(ids, t, offset, turns=0.):
    return dict(t=t, turns=turns, poses=[dict(id=i, translation=offset, rotation=[0, 0, 0])
                                         for i in ids])


def clip(op, names):
    ids = op["ids"]
    i = ids[0]
    title = names[i]
    action = op["action"]
    offsets = op["offsets"]
    out, back = "取出" + title, "装入" + title
    frames = [frame(ids, 0., [0., 0., 0.])]
    extra = {}
    if "drive" in op:
        d = op["drive"]
        turns, lead, feed = d["turns"], d["lead"], d["engagement"]
        delta = [x * feed for x in d["axis"]]
        duration = d["duration_ms"]
        if action == "adjust":
            out = back = "螺杆与压盘联动"
            detail = reverse = "螺杆转一圈，压盘只随动 1 mm，再返回原位。球头仍锁在球窝内。"
            evidence = "演示导程 1 mm/圈。球窝口半径 6.54 mm，小于球头半径 7 mm，不计拆出"
            transition = .5
            duration *= 2
            frames.extend([frame(ids, .5, delta, turns), frame(ids, 1., [0., 0., 0.])])
        else:
            out, back = "旋出" + title, "旋入" + title
            transition = duration / (duration + 950)
            duration += 950
            frames.extend([frame(ids, transition, delta, turns), frame(ids, 1., offsets[0], turns)])
            free = d["distance"] - feed
            detail = f"旋出 {abs(turns):.2f} 圈，轴向退出 {feed:.3f} mm，再直线取出 {free:.3f} mm。"
            reverse = f"沿孔轴送入 {free:.3f} mm，再旋入 {abs(turns):.2f} 圈，推进 {feed:.3f} mm。"
            handedness = "右旋" if lead > 0 else "左旋"
            evidence = f"假设{handedness}单头，导程 {abs(lead):g} mm/圈。已查回转包络，白线标记转角"
        extra.update(spin=dict(axis=d["axis"], center=d["center"], change=transition),
                     phase=f"螺旋副 · 最大残差 {d['residual']:.1e}")
    else:
        duration = 1200 * len(offsets)
        pos = [0., 0., 0.]
        for k, delta in enumerate(offsets, 1):
            pos = [x + y for x, y in zip(pos, delta, strict=True)]
            frames.append(frame(ids, k / len(offsets), pos))
        travel = math.hypot(*offsets[0])
        detail = f"沿配合方向直线移出 {travel:.2f} mm。"
        reverse = f"沿原路径直线送入 {travel:.2f} mm。"
        if action == "withdraw":
            if len(offsets) > 1:
                second = math.hypot(*offsets[1])
                detail = f"先侧退 {travel:.2f} mm 脱开侧壁，再向下抽出 {second:.2f} mm。"
                reverse = f"先上移 {second:.2f} mm，再横向送入 {travel:.2f} mm。"
            vol = op["relief"]["volume_mm3"]
            evidence = f"试算副本从 #{op['relief']['part']} 扣除交集 {vol:.5g} mm³，原件保持不变"
            if op.get("direct_axial_probe"):
                direct = op["direct_axial_probe"]["relieved"]
                if direct["status"] == "overlap":
                    evidence += f"。副本直接下拉 1 mm 仍重叠 {direct['volume_mm3']:.3f} mm³"
                elif direct["status"] == "clear":
                    evidence += "。侧退后，整个轴向包络也避开原件侧壁"
            phase = f"{len(offsets)} 段扫掠 · {sum(len(s['frames']) for s in op['checks'])} 次实体检查"
        elif action == "fitting":
            evidence = "沿管口法向分离，翻边和弹簧支架仍挡住法兰"
            phase = "STEP 分隔面与行程复核"
        elif action == "stepped_guide":
            evidence = "按台肩、圆角和孔口倒角分段检查，反方向受台肩阻挡"
            phase = "导套扫掠包络 · 零间隙滑动"
        elif action == "nut":
            evidence = "先固定螺母并旋出旋钮，螺母脱离螺杆后沿轴向移出"
            phase = "螺母外接圆柱扫掠与实体复核"
        else:
            evidence = "重算离座后的阻挡关系，校验相对剩余件的直线行程"
            phase = "连续三角网格扫掠"
        extra["phase"] = phase
    return dict(id=i, ids=ids, station=op["active"], action=action,
                remove=op.get("remove", True), label=out, assembly_label=back, detail=detail,
                assembly_detail=reverse, evidence=evidence, frames=frames, blockers=[],
                duration_ms=duration, **extra)


def checked_groups(record, main):
    """Reconstruct membership and totals before publishing a station tape."""
    expected = [i for i, step in enumerate(main) if len(step["ids"]) > 1]
    if [g["parent"] for g in record["groups"]] != expected:
        raise ValueError("Missing, reordered or duplicate parent")
    total = left = operations = 0
    for group in record["groups"]:
        if group["members"] != main[group["parent"]]["ids"]:
            raise ValueError("Parent has changed")
        remaining = set(group["members"])
        total += len(remaining)
        for op in group["steps"]:
            operations += 1
            ids = set(op["ids"])
            if op["active"] != sorted(remaining) or not ids or not ids < remaining:
                raise ValueError("Invalid station membership")
            if op.get("remove", True):
                remaining -= ids
            if any(f["status"] != "clear" for pair in op.get("checks", []) for f in pair["frames"]):
                raise ValueError("Unresolved station pose")
            if "drive" in op:
                d = op["drive"]
                if (not d["samples"] or not d["residual"] <= 1e-6
                        or not all(abs(turns*d["lead"] - mm) < 1e-6
                                   and abs(t*d["engagement"] - mm) < 1e-6
                                   for t, mm, turns in d["samples"])
                        or abs(d["turns"] - d["samples"][-1][2]) > 1e-6):
                    raise ValueError("Unverified helical segment")
        if sorted(remaining) != group["remaining"]:
            raise ValueError("Invalid remaining station parts")
        if len(remaining) > 1:
            left += len(remaining)
    if (total-left, left, operations) != (record["resolved"], record["unresolved"], record["operations"]):
        raise ValueError("Inconsistent station totals")
    return {g["parent"]: g for g in record["groups"]}


def attach(case):
    code = case["id"]
    path = SAMPLE / "subassembly" / f"{code}.json"
    if not case["grouped"]:
        return
    report = read("subassembly", code)
    if (report["id"] != code or report["parent_sha256"] != digest(SAMPLE / "plans" / path.name)
            or report["sha256"] != digest(SAMPLE / "step" / f"{code}.step")):
        raise ValueError(f"{code}: stale secondary plan")
    if "evidence_sha256" in report and digest(SAMPLE / "threads" / path.name) != report["evidence_sha256"]:
        raise ValueError(f"{code}: modified STEP evidence")
    if code == "16" and digest(SAMPLE / "threads/bushings.json") != report["guide_sha256"]:
        raise ValueError("16: modified guide evidence")
    names = {p["id"]: p["name"] for p in case["parts"]}
    main = case["steps"]
    original = case["description"]
    case["secondary"] = True
    for key in ("original", "relieved"):
        if key not in report:
            continue
        record = report[key]
        groups = checked_groups(record, main)
        steps = []
        for k, step in enumerate(main):
            steps.append(step)
            if k in groups:
                steps.extend(clip(child, names) for child in groups[k]["steps"])
        count, left = record["resolved"], record["unresolved"]
        description = (f"组内 {case['grouped']} 件已全部分离。" if not left else
                       f"组内 {case['grouped']} 件，进一步分离 {count} 件，仍有 {left} 件相连。")
        at_base = len(case["parts"]) - 1 - case["single"] - case["grouped"]
        if at_base:
            description += f"另有 {at_base} 件留在基座。"
        if key == "original":
            case["steps"] = steps
            case["resolved"] = count
            case["description"] = original if not count else description
            released = {s["id"]: s for s in steps if "station" in s and s["remove"]}
            for issue in case["issues"]:
                if issue["id"] in released:
                    step = released[issue["id"]]
                    issue.update(kind="可单拆", blockers=[], evidence=step["evidence"],
                                 detail="先随子装配离座，再在独立工位操作。" + step["detail"])
                elif issue["kind"] == "成组":
                    issue["evidence"] = "离座后仍未找到通过验证的单件拆卸路径"
                    issue["blockers"] = [i for i in issue["blockers"] if i not in released]
            notes = {
                "07": "假设右旋 0.4 mm/圈。铆钉双头限位，防尘盖受槽口阻挡。内部仍有 24 对接触待核实。",
                "08": "仅离座后取出两件管口接头。两法兰的 30 个候选方向均有阻挡。",
                "10": "球头被压盘捕获。调节采用演示导程，不计为拆解。",
                "14": "三根旋钮杆与镜座相交。仅在让位副本上试算旋出和螺母分离。",
                "16": "原件有 15 对干涉。两个导套可取出，螺钉在让位试算中旋出。",
            }
            case["note"] = notes.get(code, case["note"])
        else:
            if record["mesh_sha256"] != digest(path.with_suffix(".bin")):
                raise ValueError(f"{code}: stale hypothetical display geometry")
            note = {
                "14": "副本仅在镜座三个孔扣除初始交集。固定螺母，假设 M7 右旋 1 mm/圈。",
                "16": "副本扩大两块板的孔和过渡区。M8、M6 分别假设右旋 1.25、1 mm/圈。",
            }.get(code, "副本仅扣除原件初始交集。原始 STEP 仍有干涉，下载文件未改动。")
            case["relief"] = dict(mesh=f"subassembly/{code}.bin", variant=True, steps=steps,
                                  resolved=count, description="让位试算 · " + description, note=note)
