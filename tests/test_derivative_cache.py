"""Only reusable derivative functions may cross interval boundaries."""
from contextvars import copy_context
from concurrent.futures import ThreadPoolExecutor

import casadi as ca
import numpy as np
import pytest

from contact_transfer import Robot, SolverSettings, derivative_cache, trajectory
from contact_transfer.contacts import Capability
from contact_transfer.stage_cache import interval_derivatives
from contact_transfer.system import MechanicalSystem


def example(*, seed=0., parameter=1., coefficient=2., limit=7., reverse=False):
    """New Opti and kernel each time, including fresh primitive names."""
    opti = ca.Opti()
    x = opti.variable(2)
    p = opti.parameter()
    z = ca.MX.sym('z')
    kernel = ca.Function('cell', [z], [coefficient*ca.sin(z)], {'never_inline': True})
    inputs = [x[0]*x[1]]
    outputs = kernel.call(inputs)
    rows = [p*outputs[0]+x[0], x[1]**2]
    opti.subject_to(ca.vertcat(*(rows[::-1] if reverse else rows)) <= limit)
    opti.minimize(p*x[0]**2 + x[1]*outputs[0])
    opti.set_initial(x, seed)
    opti.set_value(p, parameter)
    timings = {}
    functions = interval_derivatives(opti, kernel, [(inputs, outputs)], timings=timings)
    # Check at current values, independent of earlier trial parameters and seed.
    weight = ca.DM([.3, -.7])
    H = ca.hessian(.6*opti.f + ca.dot(weight, opti.g), opti.x)[0]
    ref = ca.Function('oracle', [opti.x, opti.p],
                      [opti.g, ca.jacobian(opti.g, opti.x), ca.triu(H)])
    point = opti.debug.value(opti.x, opti.initial())
    args = [point, opti.value(p)]
    actual = [*functions['jac_g'](*args), functions['hess_lag'](*args, .6, weight)]
    for a, b in zip(actual, ref(*args), strict=True):
        np.testing.assert_allclose(a, b, rtol=1.e-12, atol=1.e-12)
    functions.clear()
    return timings


def test_reuse_current_seed_parameter_lru_and_scope():
    with derivative_cache(2) as cache:
        cold = example()
        assert cold['derivative_cache'] == 'miss'
        other = example(coefficient=3.)
        assert other['derivative_key'] != cold['derivative_key']
        warm = example(seed=.27, parameter=-1.5)
        assert warm['derivative_key'] == cold['derivative_key']
        assert warm['derivative_cache'] == 'hit' and warm['derivative_build_cpu_s'] == 0.
        assert example(limit=4.)['derivative_cache'] == 'miss'
        assert example()['derivative_cache'] == 'hit'
        assert example(coefficient=3.)['derivative_cache'] == 'miss'
        assert example(coefficient=3., reverse=True)['derivative_cache'] == 'miss'
        assert (cache.hits, cache.misses, cache.evictions) == (2, 5, 3)
        cache.clear()
        assert example()['derivative_cache'] == 'miss'
    assert cache.size == 0
    assert example()['derivative_cache'] == 'disabled'


def test_isolated_scopes_and_ad_settings():
    previous = ca.GlobalOptions.getMaxNumDir()
    with derivative_cache(2):
        example()
        with derivative_cache(0):
            assert example()['derivative_cache'] == 'disabled'
        with derivative_cache(1):
            assert example()['derivative_cache'] == 'miss'
        with ThreadPoolExecutor(max_workers=1) as worker:
            assert worker.submit(copy_context().run, example).result()['derivative_cache'] == 'disabled'
        try:
            ca.GlobalOptions.setMaxNumDir(4 if previous != 4 else 8)
            assert example()['derivative_cache'] == 'miss'
        finally:
            ca.GlobalOptions.setMaxNumDir(previous)
        assert example()['derivative_cache'] == 'hit'


@pytest.mark.parametrize('capacity', [True, -1, 1.5])
def test_capacity(capacity):
    with pytest.raises(ValueError, match='capacity'), derivative_cache(capacity):
        pass


def test_bypass_and_failed_build_never_poison_cache(monkeypatch):
    from importlib import import_module
    module = import_module('contact_transfer.stage_cache')
    stages = import_module('contact_transfer.stage_derivatives')

    def fail(*args, **kwargs):
        raise RuntimeError('test failure')

    with derivative_cache(1) as cache:
        example()
        with monkeypatch.context() as m:
            m.setattr(module, '_signature', fail)
            assert example(coefficient=3.)['derivative_cache'] == 'bypass'
        with monkeypatch.context() as m:
            m.setattr(stages, 'stage_derivatives', fail)
            with pytest.raises(RuntimeError, match='test failure'):
                example(coefficient=3.)
        assert example()['derivative_cache'] == 'hit'
        assert example(coefficient=3.)['derivative_cache'] == 'miss'
        assert cache.bypasses == 1


def test_centered_pmi_invalidation(slider_urdf, monkeypatch):
    """Perturb the real transcription, including changes with identical nx,ng."""
    class Transcribed(Exception):
        pass

    def stop(opti, settings):
        raise Transcribed

    monkeypatch.setattr(trajectory, 'solve', stop)

    def stage(*, mass=1., mu=.5, tip=.02, goal=.01, steps=3, cost=.01,
              load=.1, mode='implicit-sx', effort=100.):
        robot = Robot(slider_urdf).symbolic()
        path = slider_urdf.with_name('body.urdf')
        path.write_text(f'<robot name="body"><link name="panel"><inertial><mass value="{mass}"/>'
                        '<inertia ixx=".02" iyy=".02" izz=".02" ixy="0" ixz="0" iyz="0"/>'
                        '</inertial></link></robot>')
        body = Robot(path, floating_base=True).symbolic()
        system = MechanicalSystem([robot], body, external_load=lambda q, v: load*v)
        system.effort[0] = effort
        q = np.r_[0., 0., 0., 0., 0., .5, 0., 0., 0., 1.]
        end = q.copy()
        end[0] += goal
        c = trajectory.Contact('ground', [tip, 0., 0.], [0., 0., 1.],
                               Capability(mu=mu, normal_max=30.), plane_offset=.5)
        times = {}
        with pytest.raises(Transcribed):
            trajectory.solve_cito(system, q, end, [c], steps=steps, duration=.3, Q_tau=cost,
                                  configuration_update='contact_pmi_scc_centered',
                                  settings=SolverSettings(interval_derivatives=mode), timings=times)
        return times

    with derivative_cache(2):
        ref = stage()
        assert ref['derivative_cache'] == 'miss'
        assert stage()['derivative_cache'] == 'hit'
        changes = [dict(mass=1.2), dict(mu=.6), dict(tip=.03), dict(goal=.02),
                   dict(effort=90.), dict(load=.3), dict(cost=.04), dict(mode='stagewise'),
                   dict(steps=4)]
        keys = {ref['derivative_key']}
        for change in changes:
            altered = stage(**change)
            assert altered['derivative_cache'] == 'miss', change
            assert altered['derivative_key'] not in keys, change
            keys.add(altered['derivative_key'])
            if 'steps' not in change:
                assert (altered['nx'], altered['ng']) == (ref['nx'], ref['ng'])
            assert stage()['derivative_cache'] == 'hit'
        slider_urdf.write_text(slider_urdf.read_text().replace('mass value="1"', 'mass value="2"'))
        assert stage()['derivative_cache'] == 'miss'


def test_cli_scope_and_invalid_options(monkeypatch):
    from contact_transfer import cli, full_pipeline

    def run(*args, settings, **kwargs):
        assert settings.interval_derivatives == 'implicit-sx'
        assert example()['derivative_cache'] == 'miss'
        assert example()['derivative_cache'] == 'hit'
        return {'full': {'execution_passed': True}}

    monkeypatch.setattr(full_pipeline, 'run_task', run)
    flags = ['run', '--task', 'panel', '--derivative-cache-size']
    for value in ['-1', '1']:
        with pytest.raises(SystemExit) as error:
            cli.main([*flags, value])
        assert error.value.code == 2
    cli.main([*flags, '1', '--interval-derivatives', 'implicit-sx'])
    assert example()['derivative_cache'] == 'disabled'


def test_nonstandard_nested_function_bypasses_even_with_no_parameters():
    # Linear interpolants are serializable but outside the supported set.
    lut = ca.interpolant('profile', 'linear', [[0., 1., 2.]], [0., 3., 1.])
    opti = ca.Opti()
    x = opti.variable()
    z = ca.MX.sym('z')
    kernel = ca.Function('cell', [z], [ca.sin(z)], {'never_inline': True})
    inputs = [x]
    values = kernel.call(inputs)
    opti.subject_to(lut(x) + values[0] <= 1.)
    opti.minimize(x*x)
    with derivative_cache(1) as cache:
        for _ in range(2):
            info = {}
            funcs = interval_derivatives(opti, kernel, [(inputs, values)], timings=info)
            assert info['derivative_cache'] == 'bypass'
            assert float(funcs['jac_g'](.1, [])[1]) == pytest.approx(3. + np.cos(.1))
        assert cache.bypasses == 2 and cache.size == 0
