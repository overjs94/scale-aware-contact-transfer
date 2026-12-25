"""Compare exact Lagrangian derivatives including shared nonlinear knot maps."""
import casadi as ca
import numpy as np
import pytest

from contact_transfer.discretization import root_arm_kernel
from contact_transfer.embodiments import load
from contact_transfer.optimization import SolverSettings
from contact_transfer.stage_derivatives import stage_derivatives


@pytest.mark.parametrize('name', ['franka_panda', 'rb5'])
def test_chart_and_midpoint_curvature(name):
    robot = load(name)
    kernel = root_arm_kernel(robot.symbolic(), centered=True)
    n = robot.nv
    x = ca.MX.sym('x', 6*n+2)
    p = ca.MX.sym('p', 2)
    q = ca.reshape(x[:3*n], n, 3)
    v = ca.reshape(x[3*n:6*n], n, 3)
    calls, constraints = [], []
    f = ca.sumsqr(x)
    for i in range(2):
        args = [ca.sin(q[:,i]), ca.sin(q[:,i+1]), v[:,i], v[:,i+1], .1 + x[6*n+i]**2]
        out = kernel.call(args)
        calls.append((args, out))
        force, speed = out
        constraints.extend([force*p[i]+speed*q[:,i], ca.sumsqr(speed)])
        f += ca.dot(speed, force)
    g = ca.vertcat(*constraints)
    functions = stage_derivatives(x, p, f, g, kernel, calls)
    sigma = ca.MX.sym('sigma')
    lam = ca.MX.sym('lambda_g', g.numel())
    H = ca.hessian(sigma*f + ca.dot(lam, g), x)[0]
    reference = ca.Function('reference', [x,p,sigma,lam], [g,ca.jacobian(g,x),ca.triu(H)])
    rng = np.random.default_rng(423)
    for scale in [0., .2]:
        args = [scale*rng.normal(size=x.numel()), rng.normal(size=2), .37, rng.normal(size=g.numel())]
        expected = reference(*args)
        actual = (*functions['jac_g'](*args[:2]), functions['hess_lag'](*args))
        for a,b in zip(actual,expected,strict=True):
            np.testing.assert_allclose(a,b,atol=1.e-9,rtol=1.e-9)


def test_derivative_choice():
    with pytest.raises(ValueError, match='derivatives'):
        SolverSettings(interval_derivatives='bogus')


def _check_nlp_products(opti, settings):
    x, p = opti.x, opti.p
    seed = opti.debug.value(x,opti.initial())
    param = opti.value(p)
    g, J = settings.options['jac_g'](seed,param)
    v = ca.MX.sym('v', opti.nx)
    lam = ca.MX.sym('lambda_g', opti.ng)
    sigma = .7
    grad = ca.gradient(sigma*opti.f+ca.dot(lam,opti.g),x)
    ref = ca.Function('oracle',[x,p,v,lam],
                      [opti.g,ca.jtimes(opti.g,x,v),ca.jtimes(grad,x,v)])
    rng = np.random.default_rng(1987)
    for _ in range(2):
        direction = rng.normal(size=opti.nx)
        weights = rng.normal(size=opti.ng)
        H = ca.triu2symm(settings.options['hess_lag'](seed,param,sigma,weights))
        expected = ref(seed,param,direction,weights)
        for a,b in zip((g,J@direction,H@direction),expected,strict=True):
            np.testing.assert_allclose(a,b,atol=2.e-8,rtol=2.e-9)


def test_tight_insertion_products(tmp_path, monkeypatch):
    """Cross-check the 65 mm insertion with the final tight SCC work budget."""
    from dataclasses import replace
    import os
    from pathlib import Path
    if os.environ.get('CT_TEST_FULL_PMI') != '1':
        pytest.skip('Set CT_TEST_FULL_PMI=1 for assembly NLP directional products')
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from benchmark_sequence import DEFAULT_ROOT, load_recorded_plan
    from contact_transfer import trajectory
    from contact_transfer.full_pipeline import scenario_solver_settings
    from contact_transfer.full_trajectory import solve_interval

    class Checked(Exception):
        pass

    def audit(opti, settings):
        assert settings.pmi_tight_work
        _check_nlp_products(opti, settings)
        raise Checked()

    monkeypatch.setattr(trajectory,'solve',audit)
    problem, keys, archived, *_ = load_recorded_plan(
        DEFAULT_ROOT, 'assembly', model_directory=tmp_path/'models')
    config = replace(scenario_solver_settings(), interval_policy='compact',
        interval_backend='ipopt', interval_derivatives='implicit-sx',
        pmi_work_form='bounded-projection', pmi_integration_scale=100., pmi_tight_work=True,
        pmi_analytic_work=True)
    previous = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        with pytest.raises(Checked):
            solve_interval(problem,5,keys[5],keys[6],config,steps=len(archived[5].dt),
                initial_guess=archived[5],configuration_update='contact_pmi_scc_centered',
                matched_integration=True)
    finally:
        ca.GlobalOptions.setMaxNumDir(previous)


@pytest.mark.parametrize('index', [1, 4])
@pytest.mark.parametrize('derivatives', ['stagewise', 'implicit-sx'])
def test_full_interval_products(index, derivatives, tmp_path, monkeypatch):
    """Compare full NLP products at the archived seed, before entering IPOPT."""
    import os
    from pathlib import Path
    from types import SimpleNamespace
    if os.environ.get('CT_TEST_FULL_PMI') != '1':
        pytest.skip('Set CT_TEST_FULL_PMI=1 for archived 3-Panda directional derivative checks')
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import compare_pmi_contacts as protocol
    from contact_transfer import derivative_cache, trajectory

    class Checked(Exception):
        pass

    def audit(opti, settings):
        _check_nlp_products(opti, settings)
        raise Checked()

    monkeypatch.setattr(trajectory,'solve',audit)
    problem,keys,*_ = protocol.load_recorded_plan(protocol.ROOT,'panel',model_directory=tmp_path/'models')
    args = SimpleNamespace(scheme='contact_pmi_scc_centered',mode='motion_cost',verify=False,
                           derivatives=derivatives,backend='ipopt',output=tmp_path)
    previous = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        # On the implicit path compare the reused functions against direct AD
        # on a separately transcribed Opti, including the landing contact rows.
        with derivative_cache(int(derivatives == 'implicit-sx')) as cache:
            if derivatives == 'implicit-sx':
                def prepared(opti, settings):
                    raise Checked()

                with monkeypatch.context() as first:
                    first.setattr(trajectory, 'solve', prepared)
                    with pytest.raises(Checked):
                        protocol.compare(problem, keys, index, args)
            with pytest.raises(Checked):
                protocol.compare(problem, keys, index, args)
            if derivatives == 'implicit-sx':
                assert (cache.misses, cache.hits) == (1, 1)
    finally:
        ca.GlobalOptions.setMaxNumDir(previous)


@pytest.mark.parametrize('name', ['franka_panda', 'rb5', 'ur5e'])
def test_implicit_root_value_gradient_and_hessian(name):
    from contact_transfer.stage_derivatives import _implicit_derivatives, _local_derivatives

    model = load(name).symbolic()
    direct = root_arm_kernel(model, centered=True)
    solve, equations = root_arm_kernel(model, centered=True, lifted=True)
    inputs = direct.mx_in()
    z = ca.vertcat(*inputs)
    aux = ca.MX.sym('y', solve.numel_out(0))
    impulse, speed, residual = equations(*inputs, aux)
    system = ca.Function('system', [z, aux], [ca.vertcat(impulse, speed), residual])
    values = ca.Function('values', [z], [ca.vertcat(*direct(*inputs))])
    solve_flat = ca.Function('solve_aux', [z], [solve(*inputs)])
    J, H = _implicit_derivatives(solve_flat, system.expand('expanded', {'cse': True}))
    ref_J, ref_H = _local_derivatives(direct)
    rng = np.random.default_rng(908)
    n = model.nv
    for scale in (0., .15):
        q = rng.uniform(-.4, .4, n)
        point = np.r_[q, q+scale*rng.normal(size=n), scale*rng.normal(size=2*n), .075]
        weight = rng.normal(size=2*n)
        F, G = system(point, solve_flat(point))
        np.testing.assert_allclose(F, values(point), atol=1.e-11, rtol=1.e-12)
        np.testing.assert_allclose(G, 0., atol=5.e-13)
        np.testing.assert_allclose(J(point), ref_J(point), atol=1.e-9, rtol=1.e-9)
        for actual, expected in zip(H(point, weight), ref_H(point, weight), strict=True):
            np.testing.assert_allclose(actual, expected, atol=1.e-8, rtol=1.e-9)


def test_lifted_arm_excludes_noncentered_and_retreat_kernels():
    arm = load('rb5').symbolic()
    for options in ({}, {'centered': True, 'retreat': True}):
        with pytest.raises(ValueError, match='centered moving'):
            root_arm_kernel(arm, lifted=True, **options)


@pytest.mark.parametrize('task_id', ['box', 'assembly'])
@pytest.mark.parametrize('separate_work', [False, True])
def test_mixed_arm_implicit_cell_with_object_loads(tmp_path, task_id, separate_work):
    """Check cross-arm partials, free articulated bodies and passive ports."""
    from contact_transfer.discretization import midpoint_kernel, scheme
    from contact_transfer.full_scenario import FullTask
    from contact_transfer.stage_derivatives import _implicit_stage, _implicit_derivatives
    from contact_transfer.system import MechanicalSystem

    arms = [load('rb5'), load('franka_panda')]
    task = FullTask.load(task_id, tmp_path/task_id)
    system = MechanicalSystem([a.symbolic() for a in arms], task.object.symbolic(),
                              object_passive_bias=lambda q, v: .2*v,
                              external_load=lambda q, v: .1*v*ca.dot(v, v))
    rule = scheme('contact_pmi_scc_centered')
    kernel = midpoint_kernel(system, [], rule, separate_work=separate_work)
    auxiliary, lifted = _implicit_stage(system, rule, kernel)
    J, H = _implicit_derivatives(auxiliary, lifted)
    args = kernel.mx_in()
    z = ca.vertcat(*args)
    out = ca.vertcat(*kernel(*args))
    lam = ca.MX.sym('lam', out.numel())
    direction = ca.MX.sym('direction', z.numel())
    grad = ca.gradient(ca.dot(lam, out), z)
    reference = ca.Function('oracle', [z, lam, direction],
                            [out, ca.jtimes(out, z, direction), grad, ca.jtimes(grad, z, direction)])

    rng = np.random.default_rng(223)
    h = .12
    q = np.concatenate([a.neutral() for a in arms]+[task.keyframes[0]['object_q']])
    v, vn = rng.normal(0., .25, (2, system.nv))
    qn = np.concatenate([a.integrate(q[qs], h*v[vs])
                         for a, qs, vs in zip(arms, system.q_slices, system.v_slices, strict=True)]
                        +[task.object.integrate(q[system.object_q], h*v[system.object_v])])
    point = np.r_[q, qn, v, vn, h]
    weights = rng.normal(size=out.numel())
    d = rng.normal(size=z.numel())
    F, residual = lifted(point, auxiliary(point))
    np.testing.assert_allclose(residual, 0., atol=5.e-13)
    hess, gradient = H(point, weights)
    for a, b in zip((F, J(point)@d, gradient, hess@d), reference(point, weights, d), strict=True):
        np.testing.assert_allclose(a, b, rtol=2.e-9, atol=2.e-8)


@pytest.mark.parametrize('speed', [0., .01, .7])
def test_arm_work_lift_matches_direct_impulse(speed):
    from contact_transfer.discretization import ZERO_POWER
    from contact_transfer.full_validation import _native_root_port

    robot = load('franka_panda')
    arm = robot.symbolic()
    q = robot.neutral()
    v = np.linspace(-speed, speed, robot.nv)
    inputs = (q, q + .01*v, v, v, .01)
    direct, w = root_arm_kernel(arm, centered=True)(*inputs)
    base, other, port = root_arm_kernel(arm, centered=True, separate_work=True)(*inputs)
    norm, gap = map(float, (port[-2], port[-1]))
    coef = gap/norm if norm > ZERO_POWER else 0.
    np.testing.assert_allclose(w, other, atol=1e-13)
    np.testing.assert_allclose(base + coef*port[:-2], direct, atol=1e-12)
    impulse, velocity, direction = _native_root_port(robot, *inputs, True)
    np.testing.assert_allclose(np.array(base).ravel(), impulse, atol=1e-11)
    np.testing.assert_allclose(np.array(port[:-2]).ravel(), direction, atol=1e-11)
    np.testing.assert_allclose(norm, velocity@direction, atol=1e-11)
