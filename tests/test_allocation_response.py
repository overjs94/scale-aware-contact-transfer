"""Independent checks for the online correction options and body coordinates."""

import json
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.allocation_reference import (
    loaded_interfaces,
    object_rates,
    pose_rates,
    scheduled_support,
)
from contact_transfer.configuration import (
    configuration_from_dict,
    load_task_configuration,
)
from contact_transfer.contacts import Capability
from contact_transfer.full_trajectory import pose_interpolate
from contact_transfer.online_wrench import WrenchAllocator, operating_capabilities


@pytest.mark.parametrize("angle", [0.0, 1e-7, 0.005, 0.35, 2.6])
@pytest.mark.parametrize("s", [0.0, 0.37, 1.0])
def test_spline_body_rates_match_pose_and_velocity_differences(angle, s):
    # A non-aligned start and a moving translation exercise the transport term.
    r0 = Rotation.from_rotvec([0.2, 0.4, -0.3])
    r1 = r0 * Rotation.from_rotvec(np.array([0.8, -0.48, 0.36]) * angle)
    q0 = np.r_[0.1, -0.5, 0.23, r0.as_quat(), 0.4]
    q1 = np.r_[0.51, 0.1, -0.11, r1.as_quat(), 0.2]
    v0 = np.r_[np.array([0.9, 0.3, -0.12]) * angle, 0.3, 0.6, -0.4, 0.7]
    v1 = np.r_[np.array([0.03, 0.2, 0.4]) * angle, -0.1, 0.34, 0.2, 0.1]
    h = 0.61

    def sample(s):
        return pose_interpolate(q0, q1, v0, v1, h, s)

    def velocity(s):
        eps = 2.0e-6
        left, right = sample(s - eps), sample(s + eps)
        delta = right - left
        a, b = Rotation.from_quat(left[3:7]), Rotation.from_quat(right[3:7])
        R = Rotation.from_quat(sample(s)[3:7])
        return np.r_[(a.inv() * b).as_rotvec(), R.inv().apply(delta[:3]), delta[7:]] / (2 * eps * h)

    v, a = pose_rates(q0, q1, v0, v1, h, s)
    np.testing.assert_allclose(v, velocity(s), rtol=0, atol=2.0e-8)
    step = 1e-4
    np.testing.assert_allclose(
        a, (velocity(s + step) - velocity(s - step)) / (2 * step * h), rtol=1.0e-6, atol=8.0e-6
    )
    if s in (0.0, 1.0):
        np.testing.assert_allclose(v, v0 if s == 0 else v1, atol=1.0e-10)


def test_independent_bodies_and_stationary_rotation():
    obj = SimpleNamespace(
        q_slices={"a": slice(0, 7), "b": slice(7, 14)}, v_slices={"a": slice(0, 6), "b": slice(6, 12)}
    )
    q = np.tile([0.0, 0, 0, 0, 0, 0, 1], 2)
    end = q.copy()
    end[7] = 1.0
    v, a = object_rates(obj, q, end, np.zeros(12), np.zeros(12), 1.0, 0.25)
    np.testing.assert_allclose(v, np.eye(12)[9] * 1.125)
    np.testing.assert_allclose(a, np.eye(12)[9] * 3.0)
    with pytest.raises(ValueError, match="clock"):
        object_rates(obj, q, end, v, v, 0.0, 0.0)


def test_support_guard_follows_the_plan_not_simulator_contact_noise():
    trajectory = SimpleNamespace(
        dt=np.array([0.2, 0.1]),
        impulses={"tip": np.ones((2, 3)), "table": np.array([[0, 0, 2.0e-6], [0, 0, 0.1]])},
    )
    assert not scheduled_support(trajectory, 0, {"tip"})
    assert scheduled_support(trajectory, 1, {"tip"})
    assert not scheduled_support(trajectory, 1, {"tip", "table"})


def test_reserve_changes_only_online_point_cone():
    c = Capability(kind="P", mu=0.8, normal_max=30.0)
    suction = Capability(kind="S", mu=0.7, normal_max=30.0, adhesion_max=5.0)
    effective, unchanged = operating_capabilities([c, suction], 0.5, point_fraction=0.9)
    assert unchanged is suction and c.mu == 0.8
    assert effective == replace(c, mu=0.8 * 0.9)
    w = np.r_[0.0, 0, 0, 7.6, 0, 10.0]
    args = ([np.eye(6)], w, [w], [np.eye(6)], np.zeros(6), np.full(6, 30.0), [True])
    assert WrenchAllocator([c]).solve(*args)["accepted"]
    assert not WrenchAllocator([effective]).solve(*args)["accepted"]


def test_policy_round_trip_and_invalid_limits(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from benchmark_source_transfer import allocation_variant

    original = load_task_configuration("panel", {"execution": {"control_mode": "hybrid_feedback"}})
    assert "allocation_profile" not in original.to_dict()["execution"]
    p = SimpleNamespace(task_definition=SimpleNamespace(configuration=original))
    for params in (
        (0.0001, 0.03),
        (0.01, -0.01),
        (0.01, 0.03, 1.01),
        (0.01, 0.03, 0.0),
        (0.01, 0.03, np.nan),
    ):
        with pytest.raises(ValueError):
            allocation_variant(p, params)
    assert p.task_definition.configuration is original
    allocation_variant(p, (0.01, 0.03, 0.9))
    cfg = p.task_definition.configuration
    assert cfg.execution.online_allocation and cfg.execution.allocation_profile == "tracking"
    assert cfg.execution.point_friction_fraction == 0.9 and configuration_from_dict(cfg.to_dict()) == cfg
    assert original.execution.online_allocation is False


def test_unloaded_tools_are_not_reactivated_and_flags_serialize():
    caps = [SimpleNamespace(kind=c) for c in ("P", "P", "P", "G")]
    w = np.zeros((4, 6))
    w[:, 5] = [0.0, 1.0, 1.0, 0.0]
    flags = loaded_interfaces([True, True, False, True], caps, w)
    assert json.loads(json.dumps(flags)) == [False, True, False, True]
    with pytest.raises(ValueError):
        loaded_interfaces([True], caps, w)


def test_point_witness_reconstructs_moments_and_rejects_friction_error(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from audit_allocation import check_point_witness

    cap = Capability(kind="P", mu=0.8, normal_max=30.0)
    key = SimpleNamespace(positions=np.array([[0.1, 0.0, 0.0]]), rotations=np.eye(3)[None])
    row = dict(reactions=[[0, 0, 0, 7.0, 0, 10.0]], rhs=[0, -1, 0, 7.0, 0, 10.0], active=[True])
    assert check_point_witness(row, key, [cap], 0.9) == pytest.approx((0.0, 1.0))
    for changed in [
        dict(rhs=[0, 0, 0, 7.0, 0, 10.0]),
        dict(active=[False]),
        dict(reactions=[[np.nan] * 6]),
    ]:
        with pytest.raises(ValueError):
            check_point_witness(row | changed, key, [cap], 0.9)
    with pytest.raises(ValueError):
        check_point_witness(row, key, [cap], 0.8)


def test_rejected_solve_must_use_plan_and_preserve_counts(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from audit_allocation import audit_decisions

    cfg = load_task_configuration(
        "panel",
        {
            "execution": {
                "online_allocation": True,
                "allocation_dt_s": 0.01,
                "allocation_grip_fraction": 0.45,
            }
        },
    )
    p = SimpleNamespace(
        task_definition=SimpleNamespace(configuration=cfg, object=SimpleNamespace(nv=6)),
        hardware_capabilities=[SimpleNamespace(kind="P")],
    )
    plan = np.array([[0, 0, 0, 0, 0, 3.0]])
    ep = SimpleNamespace(problem=p, preparation=2.0, duration=2.01, reactions=lambda t: plan)
    summary = dict(
        policy=json.loads(json.dumps(asdict(cfg.execution))),
        total_solves=1,
        passed_solves=0,
        no_holding_interface_updates=0,
    )
    (tmp_path / "allocation-scope.json").write_text("[]")
    row = dict(reactions=plan.tolist(), accepted=False, time=2.0, wall_time_s=0.002)
    path = tmp_path / "allocation.json"
    path.write_text(json.dumps([row]))
    assert audit_decisions(tmp_path, summary, ep)["rejected"] == 1
    with pytest.raises(ValueError, match="counts"):
        audit_decisions(tmp_path, summary | dict(total_solves=0), ep)
    path.write_text(json.dumps([row | dict(reactions=(plan + 1.0).tolist())]))
    with pytest.raises(ValueError, match="fallback"):
        audit_decisions(tmp_path, summary, ep)


def test_force_on_sums_both_geom_orders_and_excludes_other_surfaces(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from measure_point_loads import force_on

    trace = SimpleNamespace(
        metadata=dict(
            contact_wrench_convention="world_moment_force_on_second_geom_at_contact", timestep=0.001
        ),
        time=np.arange(3) * 0.001,
        contact_time=np.array([0.0, 0.0, 0.001, 0.001]),
        contact_pair=np.array([["a", "b"], ["b", "a"], ["b", "a"], ["x", "a"]]),
        contact_wrench=np.c_[np.ones((4, 3)), [[0, 0, -3], [0, 0, 2], [1, 2, 3], [1, 2, 90]]],
    )
    np.testing.assert_allclose(force_on(trace, ["a"], ["b"]), [[0, 0, 5], [1, 2, 3], [0, 0, 0]])
    trace.metadata["contact_wrench_convention"] = "unknown"
    with pytest.raises(ValueError, match="convention"):
        force_on(trace, ["a"], ["b"])


def test_cli_carries_same_allocator_through_audit(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import audit_source_transfer
    import recover_source_transfer

    seen = []

    def run(*args, **kw):
        seen.append(kw["allocation"])
        return {"execution_passed": True}

    monkeypatch.setattr(recover_source_transfer, "rollout", run)
    monkeypatch.setattr(audit_source_transfer, "audit", run)
    base = ["recover", str(tmp_path), "panel", "off", "ipopt", "--replay-only"]
    for args in (
        ["--tracking-allocation", "0.9"],
        ["--allocation", ".01", "nan"],
        ["--allocation", ".01", ".03", "--tracking-allocation", "1.01"],
    ):
        monkeypatch.setattr("sys.argv", base + args)
        with pytest.raises(SystemExit) as exc:
            recover_source_transfer.main()
        assert exc.value.code == 2
    monkeypatch.setattr("sys.argv", base + ["--allocation", ".01", ".03", "--tracking-allocation", ".9"])
    recover_source_transfer.main()
    assert seen == [[0.01, 0.03, 0.9]] * 2


def test_separating_direction_rejects_an_impossible_pull_only(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from certify_point_requests import cone_separation

    args = (np.zeros((1, 3)), np.eye(3)[None], [0.8], np.array([True]))
    push = np.array([0.0, 0, 0, 0, 0, 5.0])
    assert cone_separation(*args, push) is None
    y = cone_separation(*args, -push)
    assert y is not None and y[5] > 0.8 * np.linalg.norm(y[3:5]) and y @ (-push) < 0.0
