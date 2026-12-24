"""Check the CLI maps each web option to the correct solve and replay."""
import importlib
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture
def runner(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    return importlib.import_module("run_sequence")


def test_invalid_controller_is_rejected_before_planning(runner, tmp_path):
    with pytest.raises(SystemExit) as error:
        runner.parse_args(["--task", "panel", "--backend", "ipopt", "--mode", "admittance",
                           "--output", str(tmp_path/"unused")])
    assert error.value.code == 2
    assert not (tmp_path/"unused").exists()


@pytest.mark.parametrize("mode,seconds", [("execution", "0.8"), ("material", "nan"),
                                          ("admittance", "0"), ("material", "-1")])
def test_lift_time_constant_requires_active_controller(runner, tmp_path, mode, seconds):
    with pytest.raises(SystemExit):
        runner.parse_args(["--task", "mix", "--backend", "ipopt", "--mode", mode,
                           "--output", str(tmp_path), "--admittance-time-constant-s", seconds])


def test_lift_time_constant_applies_at_replay_only(runner, monkeypatch, tmp_path):
    for name, value in (("setup", None), ("optimize_lift", {"planned": True}), ("replay_lift", True)):
        monkeypatch.setattr(runner, name, Mock(return_value=value))
    args = runner.parse_args(["--task", "rby", "--backend", "ipopt", "--mode", "material",
                              "--output", str(tmp_path/"new"), "--admittance-time-constant-s", "0.8"])
    assert runner.run(args)
    assert "admittance_time_constant_s" not in runner.setup.call_args.args[2]
    assert runner.replay_lift.call_args.kwargs["admittance_time_constant_s"] == .8


@pytest.mark.parametrize("task", ["panel", "box", "assembly"])
@pytest.mark.parametrize("backend", ["ipopt", "ci-ddp"])
def test_solve_all_intervals_then_propagate_physics_verdict(runner, monkeypatch, tmp_path, task, backend):
    solve = Mock(return_value={"planned": True})
    replay = Mock(return_value=False)
    monkeypatch.setattr(runner, "solve_sequence", solve)
    monkeypatch.setattr(runner, "replay", replay)
    folder = tmp_path / task
    args = runner.parse_args(["--task", task, "--backend", backend, "--output", str(folder)])
    assert not runner.run(args)
    settings = solve.call_args.args[0]
    assert (settings.task, settings.backend, settings.policy, settings.indices) == (task, backend, "auto", None)
    replay.assert_called_once_with(runner.DEFAULT_ROOT, folder, folder/"replay")
    solve.return_value = {"planned": False}
    assert not runner.run(args)
    assert replay.call_count == 1


@pytest.mark.parametrize(("task","support"), [("mix","rb5"), ("rby","panda")])
@pytest.mark.parametrize(("mode","control","matched"), [
    ("execution","feedforward",False), ("admittance","admittance",False), ("material","admittance",True),
])
def test_handover_material_and_controller_are_separate(runner, monkeypatch, tmp_path, task, support,
                                                        mode, control, matched):
    setup = Mock()
    solve = Mock(return_value={"planned": True})
    replay = Mock(return_value=True)
    monkeypatch.setattr(runner, "setup", setup)
    monkeypatch.setattr(runner, "optimize_lift", solve)
    monkeypatch.setattr(runner, "replay_lift", replay)
    folder = tmp_path / task
    args = runner.parse_args(["--task", task, "--backend", "ci-ddp", "--mode", mode,
                              "--output", str(folder)])
    assert runner.run(args)
    assert setup.call_args.args[1] == support
    solve.assert_called_once_with(setup.return_value, "ci-ddp", folder)
    replay.assert_called_once_with(folder, folder/"replay", setup.call_args.args[2],
                                   control=control, match_point_mu=matched)
    with pytest.raises(FileExistsError):
        runner.run(args)


def test_strict_lift_uses_same_solver_and_restores_direction_limit(runner, tmp_path, monkeypatch):
    import casadi as ca
    limit = ca.GlobalOptions.getMaxNumDir()
    for name, value in (("setup", None), ("optimize_lift", {"planned": True}), ("replay_lift", True)):
        monkeypatch.setattr(runner, name, Mock(return_value=value))
    args = runner.parse_args(["--task","mix","--strict-pmi","--mode","material",
                              "--backend","ci-ddp-merit","--output",str(tmp_path/"fresh")])
    assert runner.run(args)
    runner.optimize_lift.assert_called_once_with(None, "ci-ddp-merit", tmp_path/"fresh", strict_pmi=True)
    assert ca.GlobalOptions.getMaxNumDir() == limit
    with pytest.raises(SystemExit):
        runner.parse_args(["--task","mix","--backend","ci-ddp","--strict-pmi","--output",str(tmp_path)])
