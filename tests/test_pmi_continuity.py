from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.configuration import load_task_configuration
from contact_transfer.optimization import SolverSettings
from contact_transfer.pmi_restore import barrier_profile


def test_regularized_restoration_preserves_acceptance_and_budget():
    base = SolverSettings(
        max_iterations=240, tolerance=1e-6, acceptance_tolerance=2e-5, options={"expand": False}
    )
    assert barrier_profile(base, None) is base
    selected = replace(base, pmi_restoration_profile="regularized")
    tuned = barrier_profile(selected, None)
    assert replace(tuned, options=selected.options) == selected
    assert base.options == {"expand": False} and not tuned.options["expand"]
    assert tuned.options["ipopt.linear_solver"] == "mumps"
    assert tuned.options["ipopt.mumps_pivtol"] == 1e-4
    assert not any("tol" in k or "max_iter" in k for k in tuned.options if k != "ipopt.mumps_pivtol")
    with pytest.raises(ValueError, match="MUMPS"):
        barrier_profile(replace(selected, options={"ipopt.linear_solver": "spral"}), None)
    with pytest.raises(ValueError, match="CI-DDP"):
        barrier_profile(selected, SimpleNamespace(backend_name="ci-ddp-merit"))


@pytest.mark.parametrize("bad", [-0.1, np.nan, np.inf, True, "1ms"])
def test_invalid_filter_time(bad):
    with pytest.raises(ValueError):
        load_task_configuration("panel", {"execution": {"point_force_filter_s": bad}})


def test_point_variant_changes_only_execution(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from benchmark_source_transfer import control_variant

    cfg = load_task_configuration("panel", {"execution": {"control_mode": "hybrid_feedback"}})
    assert cfg.execution.point_force_filter_s == 0.01
    t = SimpleNamespace(configuration=cfg)
    p = SimpleNamespace(task_definition=t, capabilities=[SimpleNamespace(kind="G")])
    control_variant(p, None)
    assert t.configuration is cfg
    with pytest.raises(ValueError, match="hybrid"):
        control_variant(p, (0.002, 2.0))
    p.capabilities.append(SimpleNamespace(kind="P"))
    for params in ((-0.01, 1), (0.01, np.nan), (np.inf, 0), (0, -1)):
        with pytest.raises(ValueError):
            control_variant(p, params)
    control_variant(p, (0.002, 2.0))
    assert t.configuration == replace(
        cfg, execution=replace(cfg.execution, point_force_filter_s=0.002, force_k=2.0)
    )


def test_response_uses_matching_samples_and_shortest_rotation(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from benchmark_dwell_response import DIRECTIONS, difference

    x = np.zeros((3, 7))
    x[:, 0] = [1, 2, 3]
    x[:, 6] = 1
    y = x.copy()
    y[1, 0] += 0.004
    y[1, 5:] = [np.sin(0.03), np.cos(0.03)]
    y[-1, 6] = -1
    assert difference(x, y) == pytest.approx(dict(peak_m=0.004, peak_rad=0.06, end_m=0, end_rad=0))
    assert len(DIRECTIONS) == 7
    for z in (y[1:], y * 0, y * np.nan):
        with pytest.raises(ValueError):
            difference(x, z)


def test_lift_alignment_rejects_a_changed_start_or_plant(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from measure_lift_response import paired

    meta = dict(
        plan_id="fixed",
        compiled_model_sha256="plant",
        object_names=["panel"],
        plant={},
        guard={},
        lift_control={},
        admittance_time_constant_s=0.28,
        timestep=0.1,
        engine_version="test",
    )
    state = np.zeros((13, 1, 7))
    state[:, :, 6] = 1
    arrays = dict(time=np.arange(13) * 0.1, object_pose=state, q=state[:, :, 0], torque=state[:, :, 0])
    event = dict(start=0.2, duration=0.5, body="panel")
    forced = dict(meta, external_disturbances=[event])
    loaded = {k: v.copy() for k, v in arrays.items()}
    loaded["object_pose"][5, 0, 2] = 0.02
    ref = (meta, arrays)
    assert paired(ref, (forced, loaded))["pulse"]["peak_m"] == 0.02
    with pytest.raises(ValueError, match="plant"):
        paired(ref, (dict(forced, plant={"mass": 3}), loaded))
    loaded["q"][1, 0] = 0.01
    with pytest.raises(ValueError, match="pre-pulse"):
        paired(ref, (forced, loaded))


@pytest.mark.parametrize(
    "args",
    [
        ["--restore", "5", "--barrier", "regularized"],
        ["--point-control", ".002", "2"],
        ["--point-control", ".002", "nan", "--replay-only"],
        ["--dwell-direction", "0", "0", "0", "--replay-only"],
        ["--dwell-direction", "0", "0", "-1"],
        ["--dwell-direction", "0", "inf", "-1", "--execute"],
    ],
)
def test_invalid_replay_arguments_rejected_before_optimization(monkeypatch, tmp_path, args):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import recover_source_transfer

    monkeypatch.setattr("sys.argv", ["recover", str(tmp_path), "assembly", "off", "ci-ddp-merit", *args])
    with pytest.raises(SystemExit) as caught:
        recover_source_transfer.main()
    assert caught.value.code == 2
    assert not list(tmp_path.iterdir())


def test_cli_checks_the_actual_direction_and_feedback(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import audit_source_transfer
    import recover_source_transfer

    seen = []

    def job(*args, **kw):
        seen.append(kw)
        return {"execution_passed": True}

    monkeypatch.setattr(recover_source_transfer, "rollout", job)
    monkeypatch.setattr(audit_source_transfer, "audit", job)
    monkeypatch.setattr(
        "sys.argv",
        [
            "recover",
            str(tmp_path),
            "panel",
            "off",
            "ipopt",
            "--replay-only",
            "--point-control",
            ".002",
            "2",
            "--dwell-direction",
            "0",
            "0",
            "-1",
        ],
    )
    recover_source_transfer.main()
    assert seen == [dict(point_control=[0.002, 2.0], dwell_direction=[0.0, 0.0, -1.0])] * 2
