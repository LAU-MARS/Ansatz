"""Replay one Fusion assembly as warm-started Ansatz solves and independent cases."""

import copy
import json
import math
from pathlib import Path
import subprocess


def _write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                    encoding="utf-8")


def verify(scene: dict, out: Path, solver: Path, evaluator: Path) -> list:
    """Save each actual solver input, then replay all frames with ansatz-eval."""
    name, drive_id = scene["id"], scene["driveId"]
    model = copy.deepcopy(scene["model"])
    drives = [c["kind"] for c in model["constraints"] if c["id"] == drive_id]
    if len(drives) != 1 or drives[0]["type"] not in ("revolute", "prismatic"):
        raise ValueError(f"{name}: expected a revolute or prismatic joint #{drive_id}")
    drive = drives[0]
    if not scene["targets"]:
        raise ValueError(f"{name}: empty trajectory")

    corpus = out / "corpus"
    corpus.mkdir(parents=True)
    reports = []
    for index, target in enumerate(scene["targets"]):
        frame = corpus / f"{index:04d}"
        frame.mkdir()
        drive["drive"] = target
        source = frame / "model.json"
        _write(source, model)
        run = subprocess.run([solver, "solve"], input=source.read_bytes(),
                             capture_output=True, timeout=10)
        if run.returncode or run.stderr:
            details = (run.stderr or run.stdout).decode("utf-8", errors="replace")
            raise RuntimeError(f"{name} frame {index}: solve exit {run.returncode}\n{details}")
        report = json.loads(run.stdout)
        if report.get("outcome") != "converged":
            raise RuntimeError(f"{name} frame {index}: {report.get('outcome')}")
        reports.append(report)
        model["entities"] = report["entities"]

        expected = target
        if drive["type"] == "revolute":
            # The joint variable is atan2 in [-pi, pi]. At the cut, +pi and
            # -pi encode the same target, but the evaluator compares scalars.
            expected = math.remainder(target, math.tau)
            measured = next(j["value"] for j in report["diagnostics"]["joints"]
                            if j["constraint_id"] == drive_id)
            if abs(expected - measured) > math.pi:
                expected += math.copysign(math.tau, measured - expected)
        _write(frame / "expected.json", {
            "outcome": "converged",
            "dof_total": 6 * len(model["entities"]),
            "dof_remaining": scene.get("expectedDof", 0),
            "conflict_constraint_ids": [],
            "joints": [{"constraint_id": drive_id, "value": expected}],
        })

    _write(out / "reports.json", reports)
    run = subprocess.run([evaluator, "--solver", solver, "--corpus", corpus],
                         capture_output=True, timeout=30 + 21 * len(reports))
    if not run.stdout:
        raise RuntimeError(f"{name}: evaluator exit {run.returncode}: {run.stderr.decode()}")
    suite = json.loads(run.stdout)
    (out / "suite.json").write_bytes(run.stdout)
    summary = suite["summary"]
    if run.returncode or summary["failed"] or summary["passed"] != len(reports):
        failures = [case for case in suite["cases"] if case["status"] != "pass"]
        raise RuntimeError(f"{name}: evaluator failed {summary}, first failure: {failures[:1]}")
    return reports
