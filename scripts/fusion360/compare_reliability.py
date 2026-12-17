"""Compare two frozen direction measurements, defaulting to the original census.

Example: python scripts/fusion360/compare_reliability.py RUN2 --before RUN1
Success requires matching inputs and complete reads. This is a diagnostic
comparison, not a replacement for the independent benchmark gate.
"""

import argparse
from collections import Counter
import csv
import io
import json
import math
from pathlib import Path

from bench import DATA, DRIFT_TOL, GEOMETRY_TOL, save
from bench_reliability import PROFILES, VERIFIED, census, checked, driver, key, manifest_hash, sha


def measured(folder, frozen):
    summary = json.loads((folder / "summary.json").read_bytes())
    if (summary["geometryTolerance"], summary["driftTolerance"]) != (GEOMETRY_TOL, DRIFT_TOL):
        raise ValueError("changed evaluation tolerances")
    rows = {}
    raw = (folder / "cases.jsonl").read_bytes()
    for r in map(json.loads, raw.splitlines()):
        k = key(r)
        if k in rows or k not in frozen or any(r.get(f) != v for f, v in frozen[k].items()):
            raise ValueError(f"duplicate or changed direction {k}")
        if not math.isfinite(r["ms"]) or r["ms"] < 0:
            raise ValueError(f"invalid duration {k}")
        rows[k] = r
    counts = summary["counts"]
    if (not rows or len(rows) != counts["tested"]
            or Counter(x["status"] for x in rows.values()) != counts["byStatus"]):
        raise ValueError(f"incomplete measurement {folder}")
    return rows, dict(directory=str(folder), solver=summary["solverSha256"], sha256=sha(raw),
                      workers=summary["workers"], timeout=summary["timeoutSeconds"])


def original(folder, after):
    digest = manifest_hash(folder)
    manifest = json.loads(checked(folder / "manifest.json", digest))
    rows = {k: dict(r, status=r["baseline"]) for k, r in after.items()}
    for r in rows.values():
        for field in ("ms", "steps", "retries", "stopped", "reason", "proof", "detail", "driveProbe"):
            r.pop(field, None)
    # The compact reconstruction stores grades only. Never substitute one-cycle
    # timings for uninterrupted twenty-cycle measurements.
    if "binary" in manifest and all(r["cycles"] == 1 for r in rows.values()):
        for profile in PROFILES:
            name = f"{profile}-directions.csv"
            data = checked(folder / name, manifest["hashes"]["local-data/fusion360/full-audit/" + name])
            for v in csv.DictReader(io.StringIO(data.decode("utf-8-sig"), newline="")):
                k = v["id"], int(v["driver"]), v["coordinate"], int(v["sign"]), profile
                if k in rows and not v["control"]:
                    rows[k].update(ms=float(v["ms"]), reason=v["reason"],
                                   steps=v["steps"], retries=v["retries"])
    return rows, dict(directory=str(folder), solver=manifest.get("binary"), sha256=digest,
                      workers=10 if "binary" in manifest else None, timeout=35.)


def family(status):
    if status == "passed":
        return "motion"
    if status in ("blocked_active", "blocked_limit"):
        return "travel_limit"
    if status in ("blocked_geometry", "locked_coordinate"):
        return "geometry_or_lock"
    return "negligible" if status == "negligible" else "unresolved"


def label(a, b):
    if a == b:
        return "stable_" + family(a)
    if b == "passed":
        return "gained_motion"
    if a == "passed":
        return "lost_motion"
    if a in VERIFIED and b not in VERIFIED:
        return "lost_verification"
    if a not in VERIFIED and b in VERIFIED:
        return "gained_verification"
    return "changed_" + ("refusal" if b in VERIFIED else "unresolved")


def compare(before, after):
    if before.keys() != after.keys():
        raise ValueError("direction sets differ, replay both with identical filters")
    rows = []
    for k in sorted(after):
        a, b = before[k], after[k]
        old, new = a["status"], b["status"]
        item = dict(volume=b["volume"], id=b["id"], driver=driver(b), sign=b["sign"],
                    profile=b["profile"], target=b["target"], endpoint=b["endpoint"],
                    type=b["type"], topology=b["topology"], cycles=b["cycles"],
                    change=label(old, new), before=old, after=new,
                    beforeFamily=family(old), afterFamily=family(new))
        for source, name in ((a, "before"), (b, "after")):
            item[name + "Reason"] = source.get("reason") or source.get("stopped")
            item[name + "Blocker"] = (source.get("proof") or {}).get("joint")
            for field in ("ms", "steps", "retries"):
                item[name + field.title()] = source.get(field)
        probe = b.get("driveProbe") or {}
        alt = probe.get("alternative_joint")
        axis = probe.get("alternative_coordinate") or ""
        if probe:
            if (not probe.get("instantaneous_only")
                    or (probe["joint_id"], probe.get("coordinate")) != (b["driver"], b["coordinate"])
                    or probe["rank_with_drive"] - probe["rank_without_drive"]
                    != probe["dof_without_drive"] - probe["dof_with_drive"]
                    or probe["dof_without_drive"] - probe["dof_with_drive"] not in (0, 1)
                    or alt is not None and (probe["rank_with_alternative"] != probe["rank_without_drive"] + 1
                                             or probe["dof_without_drive"] != probe["dof_with_drive"])):
                raise ValueError(f"inconsistent local rank evidence {k}")
        item.update(coreDofWithout=probe.get("dof_without_drive"), coreDofWith=probe.get("dof_with_drive"),
                    coreRankWithout=probe.get("rank_without_drive"), coreRankWith=probe.get("rank_with_drive"),
                    alternativeRank=probe.get("rank_with_alternative"),
                    alternative=None if alt is None else str(alt) + ("." + axis if axis else ""))
        # A fresh single-input session can verify that the suggested axis
        # moves. It cannot certify that this axis achieves the original goal.
        outcomes = [after.get((b["id"], alt, axis, sign, b["profile"]), {}).get("status")
                    if alt is not None else None for sign in (-1, 1)]
        item.update(altNegative=outcomes[0], altPositive=outcomes[1])
        item["deltaMs"] = round(b["ms"] - a["ms"], 2) if a.get("ms") is not None else None
        rows.append(item)
    return rows


def timing(rows, field):
    values = sorted(r[field] for r in rows if r[field] is not None)
    if not values:
        return None
    return dict(n=len(values), maximum=values[-1],
                **{f"p{p}": values[math.ceil(p / 100 * len(values)) - 1] for p in (50, 95, 99)})


def summarize(rows):
    stable = [r for r in rows if r["change"] == "stable_motion" and r["beforeMs"] is not None]
    open_rows = [r for r in rows if r["afterFamily"] == "unresolved"]
    probes = [r for r in open_rows if r["coreRankWithout"] is not None]
    alternatives = [r for r in probes if r["alternative"] is not None]
    counts = Counter(r["change"] for r in rows)
    return dict(tested=len(rows), assemblies=len({r["id"] for r in rows}), changes=counts,
                before=Counter(r["before"] for r in rows), after=Counter(r["after"] for r in rows),
                transitions=Counter(r["before"] + "->" + r["after"] for r in rows),
                gainedFrom=Counter(r["before"] for r in rows if r["change"] == "gained_motion"),
                lostTo=Counter(r["after"] for r in rows if r["change"] == "lost_motion"),
                affectedByLostMotion=sorted({r["id"] for r in rows if r["change"] == "lost_motion"}),
                unresolvedAfter=sorted({r["id"] for r in open_rows}),
                unresolvedByReason=Counter(r["afterReason"] or r["after"] for r in open_rows),
                localEvidence=dict(probes=len(probes), independent=sum(
                    r["coreRankWith"] > r["coreRankWithout"] for r in probes),
                    suggested=len(alternatives), alternateMotionInFreshSession=sum(
                        "passed" in (r["altNegative"], r["altPositive"]) for r in alternatives)),
                elapsedMs=dict(before=timing(rows, "beforeMs"), after=timing(rows, "afterMs"),
                               stableBefore=timing(stable, "beforeMs"), stableAfter=timing(stable, "afterMs")))


def export(folder, rows, metadata):
    folder.mkdir(parents=True, exist_ok=False)
    save(folder / "comparison.json", dict(metadata=metadata, counts=summarize(rows),
         byProfile={p: summarize([r for r in rows if r["profile"] == p]) for p in PROFILES}))
    changes = [r for r in rows if r["before"] != r["after"]]
    tail = sorted(rows, key=lambda r: -r["afterMs"])[:50]
    unresolved = [r for r in rows if r["afterFamily"] == "unresolved"]
    for name, records in (("directions", rows), ("changes", changes), ("tail", tail),
                          ("unresolved", unresolved)):
        with (folder / (name + ".csv")).open("x", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("after", type=Path, help="candidate bench_reliability output")
    parser.add_argument("--before", type=Path, help="prior bench_reliability output with the same probes")
    parser.add_argument("--audit", type=Path, default=DATA / "full-audit")
    parser.add_argument("--out", type=Path, help="new directory, default AFTER/comparison")
    args = parser.parse_args()
    suite = json.loads((args.after / "summary.json").read_bytes())["suite"]
    frozen = {key(r): r for r in census(args.audit, suite)}
    after, y = measured(args.after, frozen)
    before, x = measured(args.before, frozen) if args.before else original(args.audit, after)
    rows = compare(before, after)
    out = args.out or args.after / "comparison"
    export(out, rows, dict(before=x, after=y, matchingTimingBudget=(
        x["workers"] == y["workers"] and x["timeout"] == y["timeout"]),
        timing="Observed wall time including CLI and checker. Nearest rank. Timeouts are censored."))
    totals = summarize(rows)
    print(out, len(rows), dict(totals["changes"]))
    print("Gained motions from", dict(totals["gainedFrom"]), "Lost motions to", dict(totals["lostTo"]))
    print("Observed milliseconds", totals["elapsedMs"])


if __name__ == "__main__":
    main()
