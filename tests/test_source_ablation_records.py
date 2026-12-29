"""Paired inputs, full sequences, failures, and measured disturbances."""

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

ROOT = Path("docs/validation/pmi-target/panda")
COUNTS = {"assembly": 9, "panel": 8, "box": 7}


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize("task", COUNTS)
def test_source_transfer_preserves_paired_denominator(task):
    summary = read(ROOT / "summary.json")
    count = COUNTS[task]
    assert len(summary) == 12
    assert len({(s["task"], s["source"], s["backend"]) for s in summary}) == 12
    pulse = None
    radii = [read(ROOT / task / m / "keys/keys.json")[0]["rho"] for m in ("on", "off")]
    for mode in ("on", "off"):
        case = ROOT / task / mode
        keys = read(case / "keys/keys.json")
        assert len(keys) == count + 1
        q = []
        for i, k in enumerate(keys):
            assert k["key"] == i
            assert k["source"]["source_robustness_enabled"] == (mode == "on")
            assert k["validation"]["passed"]
            key = case / f"keys/key{i}.npz"
            assert k["file_sha256"] == hashlib.sha256(key.read_bytes()).hexdigest()
            with np.load(key) as d:
                q.append(d["q"])
        previous = None
        for solver in ("ipopt", "ci-ddp-merit"):
            path = case / solver
            (row,) = [s for s in summary if (s["task"], s["source"], s["backend"]) == (task, mode, solver)]
            if row["failed"]:
                trials = read(path / "attempts.json")
                assert row["execution_passed"] is None and row["objective"] is None
                assert not (path / "result.json").exists()
                assert row["failed"] == [r["index"] for r in trials if not r["passed"]]
                assert all(r.get("error") for r in trials if not r["passed"])
            else:
                plan = read(path / "final/planning.json")
                assert plan["planned"] and plan["strict"] and plan["tolerance"] == 1.0e-6
                trials = plan["intervals"]
                assert row["objective"] == sum(t["objective"] for t in trials)
                result = read(path / "result.json")
                assert result["execution_passed"] == row["execution_passed"]
                assert result["native"]["plan_id"] == row["plan_id"]
                assert result["scope"]["archived_indices"] == []
                assert row["dwell"]["common_radius"] == min(radii)
                forces = result["passive_objects"]["external_disturbances"]
                assert forces and forces == row["dwell"]["pulses"]
                if pulse is not None:
                    assert forces == pulse
                pulse = forces
                for k, r in enumerate(trials):
                    assert r["passed"]
                    assert (
                        r["solution_sha256"]
                        == hashlib.sha256((path / f"final/interval{k}.npz").read_bytes()).hexdigest()
                    )
            assert row["cpu_s"] == pytest.approx(sum(t["total_cpu_s"] for t in trials))
            assert [r["index"] for r in trials] == list(range(count))
            for i, trial in enumerate(trials):
                endpoints = np.asarray(q[i : i + 2], dtype="<f8")
                assert trial["endpoints_sha256"] == hashlib.sha256(endpoints.tobytes()).hexdigest()
            signature = [(r["steps"], r.get("initial_sha256")) for r in trials]
            if previous is not None:
                assert previous == signature
            previous = signature
