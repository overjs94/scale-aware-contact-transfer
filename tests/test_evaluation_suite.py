"""Independent guards for paired timing, rendering and publication."""

import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.full_pipeline import source_solver_settings, scenario_solver_settings

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def tool_modules(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    import evaluation_summary
    import prepare_replay_render
    import publish_evaluation

    return evaluation_summary, prepare_replay_render, publish_evaluation


def test_graph_expansion_is_stage_specific():
    assert source_solver_settings().options["expand"] is True
    assert source_solver_settings(expand=False).options["expand"] is False
    assert source_solver_settings(backend="sqp-daqp").options["expand"] is False
    assert scenario_solver_settings().options["expand"] is False


def test_timing_claim_requires_matched_valid_pairs(tool_modules):
    summary, _, pub = tool_modules
    raw = pub.read(pub.REVIEW / "cito.json")
    assert summary.summarize(raw)["profiles"]["fddp"]["wall_speedup"] > 1
    for key, value in [("objective", 100), ("steps", 64), ("passed", False)]:
        changed = dict(raw, trials=[dict(raw["trials"][0], **{key: value}), *raw["trials"][1:]])
        assert summary.summarize(changed)["profiles"]["fddp"]["wall_speedup"] is None
    last = raw["trials"].pop()
    assert summary.summarize(raw)["profiles"]["fddp"]["wall_speedup"] is None
    raw["trials"].extend([last, last])
    with pytest.raises(ValueError, match="Duplicate"):
        summary.summarize(raw)


def test_resume_after_rejection_rebuilds_stage_and_keeps_bad_row(tool_modules, tmp_path, monkeypatch):
    import compare_solver_profiles as compare

    calls = []

    def prepare(settings, work):
        calls.append(work)

        def run():
            if work.name == "base":
                raise RuntimeError("rejected")
            return dict(rho=0.5, certificate=True)

        return run

    monkeypatch.setattr(compare, "prepare", prepare)
    dest = tmp_path / "report.json"
    args = argparse.Namespace(
        profiles=["base", "expand"],
        stage="source",
        task="panel",
        index=0,
        rounds=2,
        cpu=20.0,
        output=dest,
    )
    with pytest.raises(RuntimeError, match="Rejected trials"):
        compare.compare(args)
    data = json.loads(dest.read_text())
    assert len(set(calls)) == len(calls) == 3
    assert [r["passed"] for r in data["trials"]] == [False, True, True, True]
    assert data["summary"]["profiles"]["expand"]["wall_speedup"] is None


def test_measured_poses_cannot_drift_or_leave_bundle(tool_modules, tmp_path):
    _, renderer, _ = tool_modules
    with pytest.raises(ValueError, match="outside"):
        renderer.checked_path(tmp_path, "../elsewhere")
    robot = SimpleNamespace(joint_names=["a", "b"], tree=SimpleNamespace(links=["wrist"]))

    def fk(q, name):
        np.testing.assert_array_equal(q, [0.3, 0.4])
        return np.eye(4)

    robot.fk = fk
    data = dict(link_names=["arm_wrist"], q=[[0.4, 0.3]], positions=[[[0.0, 0.0, 0.0]]])
    spec = dict(q_indices=[0, 1], floating_base=False, joint_names=["b", "a"], id="arm")
    assert renderer.measured_fk(robot, spec, data, 0)[1] == 0
    data["positions"][0][0][2] = 0.001
    with pytest.raises(ValueError, match="origins disagree"):
        renderer.measured_fk(robot, spec, data, 0)


def test_publication_matches_trials_and_verified_stills(tool_modules):
    _, _, pub = tool_modules
    evidence = pub.compile_results()
    assert evidence == pub.read(pub.SITE / "evidence.json")
    assert len(evidence["panel"]) == 4
    assert evidence["timings"][-1]["profiles"]["fddp"]["wall_speedup"] is None
    assert all(len(evidence["gallery"][t]) == 2 for t in ("panel", "box", "assembly"))
