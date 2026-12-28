"""Hardware-independent support decisions, conic projection and Eigen parity."""

import os
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.allocation_reference import measured_support
from contact_transfer.configuration import (
    configuration_from_dict,
    load_task_configuration,
)
from contact_transfer.contacts import Capability
from contact_transfer.finger_grasp import FingerGrasp
from contact_transfer.lift_allocation import point_map
from contact_transfer.online_wrench import WrenchAllocator

KERNELS = [
    "numpy",
    pytest.param(
        "eigen", marks=pytest.mark.skipif(os.getenv("CT_TEST_EIGEN") != "1", reason="Opt-in Eigen build")
    ),
]


def test_environment_only_softens_the_supported_free_root():
    obj = SimpleNamespace(nv=12, v_slices={"one": slice(0, 6), "two": slice(6, 12)})
    load = np.zeros(12)
    load[:3] = 20.0
    load[-1] = 0.1
    assert measured_support(obj, load, 0.5) is None
    load[-1] = 0.1001
    np.testing.assert_array_equal(
        measured_support(obj, load, 0.5), [0.0] * 6 + [4.0, 4.0, 4.0, 1.0, 1.0, 1.0]
    )
    articulated = SimpleNamespace(nv=7)
    np.testing.assert_array_equal(measured_support(articulated, np.ones(7), 1.0), [1.0] * 6 + [0.0])


def test_profile_is_opt_in_and_validated(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from benchmark_source_transfer import allocation_variant

    base = load_task_configuration("panel", {"execution": {"control_mode": "hybrid_feedback"}})
    p = SimpleNamespace(task_definition=SimpleNamespace(configuration=base))
    assert "allocation_kernel" not in base.to_dict()["execution"]
    for invalid in ("sparse", "unknown"):
        with pytest.raises(ValueError):
            allocation_variant(p, (0.01, 0.03, invalid))
    allocation_variant(p, (0.01, 0.03, "eigen"))
    config = p.task_definition.configuration
    assert config.execution.allocation_profile == "compliant"
    assert config.execution.allocation_kernel == "eigen"
    assert configuration_from_dict(config.to_dict()) == config
    with pytest.raises(ValueError):
        replace(config, execution=replace(config.execution, online_allocation=False))


@pytest.mark.parametrize("kernel", KERNELS)
def test_closed_form_1d_soft_tracking_and_hard_torque_limit(kernel):
    # Minimize (f-10)^2+(f-9)^2+(f+4)^2+1e-5 f^2 on a unilateral contact.
    w = np.array([0.0, 0, 0, 0, 0, 1])
    alloc = WrenchAllocator([Capability(normal_max=7)], kernel=kernel)
    args = ([w[None]], np.array([-4.0]), [10 * w], [w[None]], np.zeros(1))
    assert not alloc.solve(*args, np.array([20.0]), [True])["accepted"]
    for bound in (20.0, 3.0):
        out = alloc.solve(*args, np.array([bound]), [True], support=[1.0], previous=[9 * w])
        assert out["accepted"] and not out["full_dynamics_equality_enforced"]
        assert out["achieved"][0] == pytest.approx(min(15.0 / 3.00001, bound), abs=1.0e-6)
        assert out["residual"] < 2.0e-5


@pytest.mark.parametrize("kernel", KERNELS)
def test_one_free_body_retains_exact_balance_when_other_makes_contact(kernel):
    w = np.array([0.0, 0, 0, 0, 0, 1])
    maps = [np.outer(x, w) for x in np.eye(2)]
    alg = WrenchAllocator([Capability()] * 2, project_unactuated=True, kernel=kernel)
    for sign in (-1.0, 1.0):
        out = alg.solve(
            maps,
            [-9.0, 4.0 * sign],
            [w, w],
            maps,
            np.zeros(2),
            np.ones(2) * 30,
            [True, True],
            support=[1.0, 0],
            previous=[w, w],
        )
        assert out["accepted"] == (sign > 0)
        if sign > 0:
            np.testing.assert_allclose(out["achieved"], [0.0, 4.0], atol=1.0e-6)
            assert out["controlled_dynamics_rank"] == 1


@pytest.mark.parametrize("kernel", KERNELS)
def test_nonfinite_or_malformed_support_is_rejected(kernel):
    alg = WrenchAllocator([Capability()], kernel=kernel)
    args = ([np.eye(6)], np.zeros(6), np.zeros((1, 6)), [np.eye(6)], np.zeros(6), np.ones(6), [True])
    for scale in ([0.0], np.full(6, np.nan), -np.ones(6)):
        with pytest.raises(ValueError):
            alg.solve(*args, support=scale, previous=np.zeros((1, 6)))
    with pytest.raises(ValueError):
        alg.solve(*args, support=np.ones(6))


@pytest.mark.parametrize("kernel", KERNELS)
@pytest.mark.parametrize(
    "grip",
    [
        Capability("G", H=np.eye(6, dtype=int), bounds=np.ones(6) * 20),
        FingerGrasp(0.04, 0.01, 0.01, 0.8, 40.0),
    ],
)
def test_legacy_agreement_with_mixed_contacts_and_release(kernel, grip):
    caps = [grip, Capability(normal_max=15), Capability(normal_max=20)]
    maps = [np.eye(6)] * 3
    w = np.array([0.0, 0, 0, 0, 0, 10.0])
    args = (maps, 1.5 * w, [w, w, w], maps, np.zeros(6), np.full(6, 50.0), [True, True, False])
    out = WrenchAllocator(caps, kernel=kernel).solve(*args)
    ref = WrenchAllocator(caps).solve(*args)
    assert ref["accepted"] and out["accepted"]
    np.testing.assert_allclose(out["reactions"], ref["reactions"], atol=1e-5)
    np.testing.assert_allclose(out["reactions"][2], 0.0, atol=2.0e-5)


def test_mobile_reaction_origin_and_power_duality():
    R = Rotation.from_rotvec([0.6, 0.3, -0.4]).as_matrix()
    p = np.array([0.03, 0.2, -0.1])
    w = np.array([1.0, 2.0, 3.0, 0.2, -0.4, 8.0])
    v = np.arange(6, dtype=float)
    vel = np.r_[R.T @ v[:3], R.T @ (v[3:] + np.cross(v[:3], p))]
    assert v @ point_map(p, R) @ w == pytest.approx(vel @ w)


@pytest.mark.skipif(os.getenv("CT_TEST_EIGEN") != "1", reason="Opt-in Eigen build")
def test_eigen_condensed_matrices_match_numpy_on_changing_dimensions():
    caps = [Capability(), FingerGrasp(0.04, 0.01, 0.01, 0.8, 40.0), Capability()]
    reference, fast = [WrenchAllocator(caps, kernel=k) for k in ("numpy", "eigen")]
    rng = np.random.default_rng(1978)
    for n, d in [(7, 6), (21, 12), (19, 7)]:
        for weights in (None, rng.uniform(size=d)):
            args = (
                [rng.normal(size=(d, 6)) for _ in caps],
                [rng.normal(size=(n, 6)) for _ in caps],
                rng.normal(size=(3, 6)),
                rng.normal(size=d),
                weights,
                rng.normal(size=(3, 6)),
            )
            for a, b in zip(reference.matrices.condense(*args), fast.matrices.condense(*args), strict=True):
                np.testing.assert_allclose(a, b, atol=1.0e-11, rtol=1.0e-12)


def test_argv_for_compliant_replay_and_audit(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import audit_source_transfer
    import recover_source_transfer

    calls = []

    def capture(*args, **kwargs):
        calls.append(kwargs["allocation"])
        return {"execution_passed": True}

    monkeypatch.setattr(recover_source_transfer, "rollout", capture)
    monkeypatch.setattr(audit_source_transfer, "audit", capture)
    base = [
        "recover",
        str(tmp_path),
        "panel",
        "on",
        "ipopt",
        "--replay-only",
        "--compliant-allocation",
        "numpy",
    ]
    for extra in ([], ["--allocation", ".01", ".03", "--tracking-allocation", ".8"]):
        monkeypatch.setattr("sys.argv", base + extra)
        with pytest.raises(SystemExit) as exc:
            recover_source_transfer.main()
        assert exc.value.code == 2
    monkeypatch.setattr("sys.argv", base + ["--allocation", ".01", ".03"])
    recover_source_transfer.main()
    assert calls == [[0.01, 0.03, "numpy"]] * 2


def test_command_audit_detects_wrong_wrench_and_support_scope(monkeypatch, tmp_path):
    import json
    from dataclasses import asdict

    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from audit_allocation import audit_decisions

    cfg = load_task_configuration(
        "panel",
        {
            "execution": {
                "online_allocation": True,
                "allocation_dt_s": 0.01,
                "allocation_kernel": "numpy",
                "allocation_profile": "compliant",
                "allocation_grip_fraction": 0.45,
            }
        },
    )
    obj = SimpleNamespace(nv=6)
    p = SimpleNamespace(
        hardware_capabilities=[Capability()], task_definition=SimpleNamespace(object=obj, configuration=cfg)
    )
    key = SimpleNamespace(positions=np.zeros((1, 3)), rotations=np.eye(3)[None])
    ep = SimpleNamespace(
        problem=p, keyframes=[key], preparation=2.0, duration=2.01, phase=lambda t: (0, 0, 0.0)
    )
    info = dict(
        policy=json.loads(json.dumps(asdict(cfg.execution))),
        total_solves=1,
        passed_solves=1,
        no_holding_interface_updates=0,
    )
    (tmp_path / "allocation-scope.json").write_text("[]")
    path = tmp_path / "allocation.json"
    w = np.array([0, 0, 0, 0, 0, 3.0])
    weights = measured_support(obj, w, cfg.target.characteristic_length_m)
    row = dict(
        time=2.0,
        status="Solved",
        accepted=True,
        active=[True],
        wall_time_s=0.002,
        residual=0.0,
        measured_environment=w.tolist(),
        support_weights=weights.tolist(),
        rhs=(-w).tolist(),
        achieved_rhs=w.tolist(),
        reactions=[w.tolist()],
        unactuated_request=[0.0] * 6,
        full_dynamics_equality_enforced=False,
    )
    path.write_text(json.dumps([row]))
    result = audit_decisions(tmp_path, info, ep)
    assert result["support_point_witnesses"] == 1 and not result["full_rank_point_witnesses"]
    assert result["peak_weighted_correction_N"] == 6.0
    for changed in (
        {"measured_environment": [0.0] * 6},
        {"achieved_rhs": [0.0] * 6},
        {"full_dynamics_equality_enforced": True},
    ):
        path.write_text(json.dumps([row | changed]))
        with pytest.raises(ValueError):
            audit_decisions(tmp_path, info, ep)
