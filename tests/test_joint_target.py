"""Joint realization, ablation pairing and physical-measurement regressions."""

from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.lift_realization import check_policy
from contact_transfer.transfer_lift import lift_keys, setup

ROOT = Path("docs/validation/pmi-target")


@pytest.fixture
def study(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import benchmark_joint_lift

    return benchmark_joint_lift


def test_archive_has_all_attempts(study):
    rows = study.paired(ROOT)
    assert rows == study.read_json(ROOT / "summary.json")
    assert len(set(r["trace_sha256"] for r in rows)) == len(rows)
    assert len(rows) == 12 * len(study.STAGES)
    assert not sum(r["saturated_samples"] for r in rows)
    assert sum(r["execution_passed"] for r in rows if r["stage"] == "nominal") == 0
    assert sum(r["continuous_passed"] for r in rows if r["stage"] == "slow") == 10
    final = [s for s in rows if s["stage"] == "intermediate"]
    assert len(final) == 12 and all(s["continuous_passed"] for s in final)
    assert sum(s["below_2N_ticks"] for s in final if s["source"] == "on") == 0
    assert sum(s["below_2N_ticks"] for s in final if s["source"] == "off") == 69
    for stage in study.STAGES:
        for mode in study.MODES:
            for method in study.METHODS:
                cert = study.read_json(ROOT / f"certificates/{mode}/{method}.json")
                assert cert["planned_peak_ratio"] <= 0.900001
                assert cert["planned_min_normal_N"] >= 3.999999
                assert min(cert["capacity"]["mass"]["bound_N"]) > study.protocol(stage)["pulse_peak_N"]


def test_disallow_prefix_substitution(study, monkeypatch):
    original = study.read_json

    def modified(path):
        data = original(path)
        if str(path).endswith("slow/mass/off/ipopt/late/audit.json"):
            data["windows"]["late"]["prefix"] = "changed"
        return data

    monkeypatch.setattr(study, "read_json", modified)
    with pytest.raises(ValueError, match="prefix"):
        study.paired(ROOT)


@pytest.mark.parametrize("mode", ["on", "off"])
def test_replay_realized_ik_and_reject_stale_record(tmp_path, mode, study):
    pytest.importorskip("clarabel")
    folder = ROOT / f"plans/{mode}/rb5-ipopt"
    plan = study.read_json(folder / "planning.json")
    record = plan["target_realization"]
    other = study.read_json(ROOT / f"plans/{mode}/rb5-ci-ddp-merit/planning.json")
    assert record == other["target_realization"]
    p = setup(tmp_path, "rb5", plan["config"])
    for field, update in (
        ("vertices", lambda _: 1),
        ("positions", lambda x: (np.array(x) + 0.05).tolist()),
        ("prior", lambda x: x[::-1]),
        ("rho", lambda x: [x[0] + 100, *x[1:]]),
    ):
        bad = deepcopy(record)
        bad[field] = update(record[field])
        with pytest.raises(ValueError):
            lift_keys(p, target_record=bad)
        assert not hasattr(p, "target_record")
    keys = lift_keys(p, target_record=record)
    assert np.array_equal(keys[0], keys[1])
    assert p.source == plan["source"]
    assert p.target_record["independent"][0]["gravity_peak_ratio"] <= 0.9000001
    assert min(a["capacity"] for a in p.target_record["independent"]) > 0
    keys[0][0] += 0.5
    assert not np.array_equal(keys[0], lift_keys(p)[0])
    with pytest.raises(ValueError):
        lift_keys(p, target_record=bad)


@pytest.mark.parametrize("invalid", [True, 0.0, -1.0, float("nan")])
def test_invalid_policy(study, invalid):
    with pytest.raises(ValueError):
        check_policy(dict(study.TARGET, radius_m=invalid))


def test_dwell_radius_can_only_reduce_applied_load(study):
    from replay_sequence import dwell_pulses

    first = SimpleNamespace(objective_mode="fixed_mode_dwell", q=np.zeros((2, 3)), v=np.zeros((2, 3)))
    cfg = SimpleNamespace(
        disturbance=SimpleNamespace(validation_fraction=0.5, kind="force", target_scales=[1.0] * 6)
    )
    episode = SimpleNamespace(
        keyframes=[SimpleNamespace(rho=1.0, q=np.zeros(3))],
        trajectories=[first],
        problem=SimpleNamespace(task_definition=SimpleNamespace(configuration=cfg, object=None)),
    )
    for bad in (2.0, 0.0, -1.0, np.nan):
        with pytest.raises(ValueError, match="radius"):
            dwell_pulses(episode, [0.0, 0.0, 1.0], radius=bad)


def test_normal_feedback_leaves_tangential_motion_to_the_reference():
    from contact_transfer.transfer_lift import LiftAdmittance

    c = LiftAdmittance.__new__(LiftAdmittance)
    c.normal_only = True
    c.normal = np.array([0.0, 0.0, -1.0])
    c.offset = np.zeros((2, 3))
    c.release = 6.0
    c.time_constant_s = 0.2
    c.mobility = 0.0008
    c.reaction_reference = lambda t: np.tile([0.0, 0.0, 0.0, 5.0, -3.0, -4.0], (3, 1))
    c.observe(None, SimpleNamespace(opt=SimpleNamespace(timestep=0.001)), SimpleNamespace(ncon=0), 2.0)
    np.testing.assert_allclose(c.offset[:, :2], 0.0)
    np.testing.assert_allclose(c.offset[:, 2], 0.001 * 0.0008 * 4 / 1.005)


def test_rolling_audit_has_same_physical_inputs(study):
    prior = study.read_json(study.ROOT / "mobile/audit.json")
    run = study.read_json(ROOT / "mobile/audit.json")
    settings = study.read_json(ROOT / "mobile/planning.json")
    assert prior["plan_id"] == settings["rolling_pmi"]["seed_id"] != run["plan_id"]
    assert run["plan_id"] == settings["plan_id"]
    study.same(
        prior,
        run,
        (
            "initial_state_sha256",
            "case_id",
            "compiled_model_sha256",
            "timestep",
            "engine_version",
            "control",
            "tracking_reserve",
        ),
    )
    assert run["passed"] and not run["saturated_samples"]
    assert settings["rolling_pmi"]["work_J"] < 1.0e-8


def test_reserved_pulse_is_orthogonal_and_uses_the_frozen_plan(study):
    from benchmark_lift_holdout import scenarios
    from lift_orthogonal import heldout
    from report_sequences import digest

    path = ROOT / "orthogonal"
    report = study.read_json(path / "summary.json")
    cfg = heldout()
    assert report["protocol"] == cfg
    pulse = scenarios(cfg)["orthogonal"]["disturbances"][0]
    assert np.dot(pulse.force_world_N, [1, -2, 1]) == pytest.approx(0)
    assert np.linalg.norm(pulse.force_world_N) == pytest.approx(3.6)
    assert {(x["source"], x["solver"]) for x in report["trials"]} == {
        (m, s) for m in study.MODES for s in study.METHODS
    }
    for r in report["trials"]:
        mode, solver = r["source"], r["solver"]
        baseline = study.read_json(ROOT / "intermediate/mass" / mode / solver / "baseline/audit.json")
        assert r["baseline_sha256"] == baseline["trace_sha256"]
        study.same(r, baseline, ("plan_id", "initial_pose", "model"))
        output = path / mode / solver / "result.json"
        result = study.read_json(output)
        study.same(result, cfg["control"], cfg["control"].keys())
        assert digest(output) == r["result_sha256"]
        assert r["continuous_passed"] and r["saturated_samples"] == 0 and r["separated"] == 0
        np.testing.assert_allclose(result["external_disturbances"][0]["force_world_N"], pulse.force_world_N)
