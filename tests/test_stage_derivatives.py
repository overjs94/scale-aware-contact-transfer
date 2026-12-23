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


@pytest.mark.parametrize('index', [1, 4])
def test_full_interval_products(index, tmp_path, monkeypatch):
    """Compare full NLP products at the archived seed, before entering IPOPT."""
    import os
    from pathlib import Path
    from types import SimpleNamespace
    if os.environ.get('CT_TEST_FULL_PMI') != '1':
        pytest.skip('Set CT_TEST_FULL_PMI=1 for archived 3-Panda directional derivative checks')
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import compare_pmi_contacts as protocol
    from contact_transfer import trajectory

    class Checked(Exception):
        pass

    def audit(opti, settings):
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
        raise Checked()

    monkeypatch.setattr(trajectory,'solve',audit)
    problem,keys,*_ = protocol.load_recorded_plan(protocol.ROOT,'panel',model_directory=tmp_path/'models')
    args = SimpleNamespace(scheme='contact_pmi_scc_centered',mode='motion_cost',verify=False,
                           derivatives='stagewise',backend='ipopt',output=tmp_path)
    previous = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        with pytest.raises(Checked):
            protocol.compare(problem,keys,index,args)
    finally:
        ca.GlobalOptions.setMaxNumDir(previous)
