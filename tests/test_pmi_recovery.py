"""Verify predictor accounting, the actual Riccati correction and replay gates."""

from pathlib import Path

import casadi as ca
import numpy as np
import pytest

from contact_transfer.optimization import SolverSettings
from contact_transfer.pmi_ipopt import staged_solve


def test_signed_warm_start_with_actual_riccati_sweep():
    o = ca.Opti()
    q, v, u = o.variable(1, 4), o.variable(1, 4), o.variable(1, 3)
    o.subject_to(q[0] == 0.0)
    o.subject_to(v[0] == 0.0)
    for i in range(3):
        o.subject_to(q[i + 1] == q[i] + v[i])
        o.subject_to(v[i + 1] == v[i] + u[i])
        o.subject_to(o.bounded(-1.0, u[i], 1.0))
    o.minimize(ca.sumsqr(q - 2.0) + ca.sumsqr(v) + 0.02 * ca.sumsqr(u))
    args = [o.x, o.p]
    J = ca.Function("jac_g", args, [o.g, ca.jacobian(o.g, o.x)])
    sig, lam = ca.MX.sym("s"), ca.MX.sym("lam", o.ng)
    H = ca.Function(
        "hess_lag", args + [sig, lam], [ca.triu(ca.hessian(sig * o.f + ca.dot(lam, o.g), o.x)[0])]
    )
    s = SolverSettings(
        interval_backend="ci-ddp-merit",
        ipopt_predictor_iterations=1,
        tolerance=1e-6,
        max_iterations=40,
        options={"expand": False, "jac_g": J, "hess_lag": H, "ipopt.max_cpu_time": 20.0},
    )
    _, solver = s.for_interval()

    def correct(settings, dual):
        assert settings.max_iterations == 39 and settings.options["ipopt.max_cpu_time"] < 20.0
        assert settings.ipopt_predictor_iterations == 0
        np.testing.assert_array_equal(dual, o.debug.value(o.lam_g, o.initial()))
        answer, _ = solver(o, q, v, u, ca.DM.ones(3), {}, {}, [o.nx] * 3, settings, initial_dual=dual)
        return answer, solver.multipliers

    info = {}
    sol, err, n = staged_solve(o, s, info, corrector=correct)
    assert n == 1 and 0 < sol.stats()["iter_count"] <= 39
    assert info["predictor_transfer"] == "primal_dual"
    assert err == info["kkt"]["primal"]
    assert max(info["kkt"].values()) <= s.tolerance
    assert solver.history[-1]["stop"] == "strict"
    assert abs(sol.value(u)[0] - 1.0) < 1.0e-5
    with pytest.raises(ValueError, match="multipliers"):
        solver.solve(initial_dual=np.full(o.ng, np.nan))


@pytest.fixture()
def runner(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    import recover_source_transfer

    return recover_source_transfer


def test_strict_profiles_keep_the_original_problem(runner, tmp_path):
    for task, k in (("box", 4), ("assembly", 5), ("panel", 4)):
        for backend in ("ipopt", "ci-ddp-merit"):
            base = runner.trial_args(task, backend, tmp_path, k, 0)
            retry = runner.trial_args(task, backend, tmp_path, k, 30)
            assert retry.ipopt_predictor_iterations == 30
            assert not retry.small_barrier and retry.strict and not retry.acceptable
            assert base.small_barrier == (task == "assembly")
            for key in set(vars(base)) - {"ipopt_predictor_iterations", "small_barrier"}:
                assert getattr(retry, key) == getattr(base, key)


def test_partial_or_mismatched_retries_cannot_reach_rollout(runner, tmp_path):
    from collect_pmi_sequence import assemble

    from contact_transfer.full_recording import write_json

    fixture = Path("docs/validation/pmi-target/panda/box/on/ipopt")
    parts = []
    for i in range(2):
        path = tmp_path / f"batch{i}"
        write_json(path / "planning.json", runner.read_json(fixture / f"batch{i}.json"))
        parts.append(path)
    with pytest.raises(ValueError, match="partial"):
        assemble(parts, tmp_path / "out")
    trial = runner.read_json(parts[0] / "planning.json")
    row = next(r for r in trial["intervals"] if not r["passed"])
    for key, value in [
        ("endpoints_sha256", "other"),
        ("initial_sha256", "other"),
        ("tight_work", True),
        ("integration_scale", 10.0),
        ("analytic_work", True),
        ("max_iterations", 241),
    ]:
        retry = tmp_path / "retry"
        write_json(retry / "planning.json", {**trial, "intervals": [{**row, key: value}]})
        with pytest.raises(ValueError, match=key):
            assemble(parts, tmp_path / "out", retries=[retry])
    assert not (tmp_path / "out").exists()


def test_zero_step_ddp_is_not_a_ddp_success(runner, tmp_path):
    from types import SimpleNamespace

    from replay_sequence import check_predictor

    phase = dict(limit=30, iterations=30, cpu_s=1.0, status="Maximum_Iterations_Exceeded")
    kkt = dict(primal=0.0, stationarity=0.0, dual_sign=0.0, complementarity=0.0)
    plan = dict(strict=True, backend="ci-ddp-merit", tolerance=1e-6)
    row = dict(
        ipopt_predictor=phase,
        kkt=kkt,
        max_iterations=240,
        solver_cpu_s=2.0,
        predictor_transfer="primal_dual",
    )
    result = SimpleNamespace(
        primal_residual=0.0, continuation=dict(ipopt_predictor_iterations=30, motion_iterations=[30, 5])
    )
    check_predictor(plan, row, result)
    for bad in [
        dict(predictor_transfer=None),
        dict(kkt={**kkt, "dual_sign": 1.1e-6}),
        dict(ipopt_predictor={**phase, "cpu_s": 2.1}),
    ]:
        with pytest.raises(ValueError, match="Unverified"):
            check_predictor(plan, {**row, **bad}, result)
    for steps in [[30, 0], [30, 211], [30, -1]]:
        result.continuation["motion_iterations"] = steps
        with pytest.raises(ValueError, match="Unverified"):
            check_predictor(plan, row, result)


def test_projection_fixes_only_selected_columns_and_respects_other_rows():
    from contact_transfer.pmi_restore import project

    x = ca.MX.sym("x", 3)
    g = ca.vertcat(x[0] + x[1] - x[2], x[0])
    jac = ca.Function("project_test", [x, ca.MX.sym("p")], [g, ca.jacobian(g, x)])
    seed = np.array([0.0, 1.0, 1.2])
    candidate, errors = project(
        jac, 0, seed, np.array([0.0, -0.07]), np.array([0.0, 0.07]), np.array([0]), np.ones(1), 10
    )
    np.testing.assert_array_equal(candidate[1:], seed[1:])
    assert candidate[0] == pytest.approx(0.1)
    assert errors[-1] >= min(errors) and min(errors) < errors[0]
    np.testing.assert_array_equal(seed, [0.0, 1.0, 1.2])


def test_torque_elimination_on_bad_coupled_step():
    from contact_transfer.pmi_restore import project

    # A first tangent step on a high curvature momentum row overshoots.
    x = ca.MX.sym("x", 2)
    g = ca.vertcat(x[0] - 0.1, 1.0e3 * x[0] ** 2 + x[1], x[1])
    jac = ca.Function("project_test", [x, ca.MX.sym("p")], [g, ca.jacobian(g, x)])
    candidate, err = project(
        jac,
        0,
        np.zeros(2),
        np.array([0.0, 0.0, -15.0]),
        np.array([0.0, 0.0, 15.0]),
        np.arange(2),
        np.ones(2),
        10,
        torque=np.array([1]),
    )
    assert err[1] > err[0] and min(err) < 1e-7
    np.testing.assert_allclose(candidate, [0.1, -10.0], atol=1e-5)


def test_restoration_budget_and_gate(runner):
    from types import SimpleNamespace

    from replay_sequence import check_restoration

    plan = dict(strict=True, tolerance=1e-6)
    meta = dict(limit=10, cpu_s=0.1, primal=[0.02, 1e-4], seed_sha256="a" * 64)
    row = dict(
        arm_restoration=meta,
        max_iterations=240,
        solver_cpu_s=1.0,
        iterations=[230],
        work_form="bounded",
        kkt=dict(primal=0.0, stationarity=0.0, dual_sign=0.0, complementarity=0.0),
    )
    result = SimpleNamespace(
        primal_residual=0.0, continuation=dict(arm_restoration=True, motion_iterations=[230])
    )
    check_restoration(plan, row, result)
    for change in [
        dict(arm_restoration=None),
        dict(arm_restoration={**meta, "primal": [np.inf]}),
        dict(max_iterations=239),
        dict(work_form="direct"),
        dict(ipopt_predictor={"limit": 30}),
        dict(kkt={**row["kkt"], "stationarity": 2e-6}),
    ]:
        with pytest.raises(ValueError, match="restoration"):
            check_restoration(plan, {**row, **change}, result)


def test_restoration_requires_a_matched_clock_and_fixed_arms(runner):
    from types import SimpleNamespace

    from contact_transfer.pmi_restore import transport

    reference = runner.reference_motion("assembly", 5)
    obj = SimpleNamespace(
        system=SimpleNamespace(object_v=slice(2, 8), nu=2), robots=[SimpleNamespace(floating_base=True)]
    )
    with pytest.raises(ValueError, match="fixed bases"):
        transport(obj, reference, reference, [])
    obj.robots[0].floating_base = False
    with pytest.raises(ValueError, match="positive clock"):
        transport(obj, reference, SimpleNamespace(dt=reference.dt * 2), [])


def test_changed_anchor_preserves_link_wrench_without_loading_another_link():
    from types import SimpleNamespace

    from contact_transfer.pmi_restore import balance_point_shift

    R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    point = SimpleNamespace(
        name="support",
        object_frame="moving",
        sticking_steps=(0,),
        capability=SimpleNamespace(kind="P"),
        point_object=np.array([0.03, 0.01, 0.02]),
        basis=lambda: R,
        robot_index=0,
        attached_steps=(),
    )

    def grasp(name, frame):
        return SimpleNamespace(
            name=name,
            object_frame=frame,
            attached_steps=(0,),
            sticking_steps=(),
            robot_index=1,
            capability=SimpleNamespace(kind="G", has_moment=True),
            basis=lambda: R,
            force_coordinates=None,
        )

    contacts = [point, grasp("a", "moving"), grasp("b", "moving"), grasp("c", "base")]
    impulses = {"support": np.array([[1.0, -2.0, 3.0]]), **{n: np.zeros((1, 6)) for n in "abc"}}
    old = np.array([0.0, 0.12, -0.04])
    balance_point_shift(SimpleNamespace(impulses=impulses), contacts, {"support": (old, R)})
    force = R @ impulses["support"][0]
    moment = sum(R @ impulses[k][0, :3] for k in "ab")
    np.testing.assert_allclose(np.cross(old, force), np.cross(point.point_object, force) + moment)
    np.testing.assert_array_equal(impulses["a"], impulses["b"])
    assert not impulses["c"].any()
    assert not impulses["a"][0, 3:].any()


def test_restoration_barrier_is_local_and_never_changes_termination():
    from contact_transfer.pmi_restore import barrier_profile
    from contact_transfer.strict_pmi import strict_settings

    base = strict_settings(
        SolverSettings(interval_backend="ci-ddp-merit", pmi_restoration_profile="low", tolerance=1e-6)
    )
    _, low = base.for_interval()
    _, other = base.for_interval()
    assert barrier_profile(base, low) is base
    assert low.initial_barrier == 1e-9 and low.narrow_barrier_floor == 1e-12
    assert other.initial_barrier == 1e-7 and other.narrow_barrier_floor == 1e-9
    numerical = barrier_profile(base, None)
    assert numerical.options["ipopt.mu_init"] == 1e-12
    for key in [
        "ipopt.acceptable_iter",
        "ipopt.dual_inf_tol",
        "ipopt.compl_inf_tol",
        "ipopt.constr_viol_tol",
    ]:
        assert numerical.options[key] == base.options[key]
    assert numerical.tolerance == base.tolerance and numerical.max_iterations == base.max_iterations
    assert "ipopt.mu_init" not in base.options
    with pytest.raises(ValueError, match="barrier profile"):
        SolverSettings(pmi_restoration_profile="unknown")
    with pytest.raises(ValueError, match="barrier"):
        barrier_profile(SolverSettings(pmi_restoration_profile="mu-based"), other)
