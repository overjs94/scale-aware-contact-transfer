"""Strict IPOPT startup, final unscaled optimality and matched initialization."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import casadi as ca
import numpy as np
import pytest

from contact_transfer import pmi_ipopt
from contact_transfer.optimization import SolverSettings, NLPRejectedError

ROOT = Path('docs/validation/pmi-ipopt')


def program():
    o = ca.Opti()
    x = o.variable(4)
    target = o.parameter()
    o.set_value(target, 2.)
    o.minimize(ca.sumsqr(x-target))
    o.subject_to(x[0] == x[1])
    o.subject_to(x[2] <= 1.)
    o.subject_to(ca.sumsqr(x[:2]) <= 1.)
    o.subject_to(x[3] >= 3.)
    o.subject_to(ca.sumsqr(x) <= 100.)
    args = [o.x, o.p]
    J = ca.Function('jac_g',args,[o.g,ca.jacobian(o.g,o.x)])
    sig, lam = ca.MX.sym('s'), ca.MX.sym('lam',o.ng)
    H = ca.Function('hess_lag',args+[sig,lam],
                    [ca.triu(ca.hessian(sig*o.f+ca.dot(lam,o.g),o.x)[0])])
    s = SolverSettings(ipopt_predictor_iterations=2, tolerance=1e-6, max_iterations=40,
                       options={'expand':False, 'jac_g':J, 'hess_lag':H, 'ipopt.max_cpu_time':30.})
    return o, s


def test_selected_curvature_keeps_local_inequality_only():
    o, s = program()
    H, count = pmi_ipopt.predictor_curvature(o,s.options['jac_g'])
    assert count == 3
    actual = H(np.ones(4),2.,1.,[10.,20.,3.,40.,1000.])
    np.testing.assert_allclose(actual, np.diag([8.,8.,2.,2.])+1e-8*np.eye(4),atol=1e-14,rtol=0.)


def test_both_phases_use_same_transcription_and_share_budget(monkeypatch):
    o, s = program()
    original = pmi_ipopt.solve
    calls = []

    def record(opti, settings):
        calls.append(settings)
        assert opti.nx == o.nx and opti.ng == o.ng
        assert ca.is_equal(opti.f, o.f)
        assert settings.options['jac_g'] is s.options['jac_g']
        assert settings.options['ipopt.acceptable_iter'] == 0
        assert settings.options['ipopt.bound_relax_factor'] == 0
        return original(opti, settings)

    monkeypatch.setattr(pmi_ipopt,'solve',record)
    timing = {}
    solution, residual, count = pmi_ipopt.staged_solve(o,s,timing)
    assert count == 2 and len(calls) == 2
    assert solution.stats()['return_status'] == 'Solve_Succeeded'
    assert timing['ipopt_predictor']['status'] == 'Maximum_Iterations_Exceeded'
    assert sum(c.max_iterations for c in calls) == s.max_iterations
    assert calls[1].options['ipopt.max_cpu_time'] < calls[0].options['ipopt.max_cpu_time']
    assert calls[0].options['hess_lag'] is not calls[1].options['hess_lag']
    assert calls[1].options['hess_lag'] is s.options['hess_lag']
    assert max(timing['kkt'].values()) <= s.tolerance
    assert residual == timing['kkt']['primal']
    np.testing.assert_allclose(solution.value(o.x),[.5**.5,.5**.5,1.,3.],atol=1e-6)
    assert 'ipopt.warm_start_init_point' not in s.options


@pytest.mark.parametrize('key', ['stationarity','primal','dual_sign','complementarity'])
def test_reject_if_direct_kkt_check_fails(key,monkeypatch):
    o, s = program()
    monkeypatch.setattr(pmi_ipopt, 'kkt_residuals', lambda *_: {key:1.01*s.tolerance})
    with pytest.raises(ValueError, match='KKT'):
        pmi_ipopt.staged_solve(o,s)


def test_invalid_budgets_and_rejected_initializer(monkeypatch):
    o, s = program()
    for invalid in (-1, True, 2.5):
        with pytest.raises(ValueError, match='predictor'):
            replace(s,ipopt_predictor_iterations=invalid)
    with pytest.raises(ValueError, match='budget'):
        pmi_ipopt.staged_solve(o,replace(s,max_iterations=2))

    def failed(*_):
        raise NLPRejectedError('ipopt','Error_In_Step_Computation')

    monkeypatch.setattr(pmi_ipopt, 'solve', failed)
    with pytest.raises(NLPRejectedError,match='Error_In_Step'):
        pmi_ipopt.staged_solve(o,s)


def test_only_ipopt_gets_independent_predictor(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_strict_pmi as runner
    from benchmark_sequence import motion_profile
    config = runner.read_json(ROOT/'protocol.json')['assembly']
    runner.validate_protocol('assembly',config)
    group = config['batches'][-1]
    for method in runner.METHODS:
        cmd = runner.command('assembly',method,tmp_path,**group)
        assert ('--ipopt-predictor-iterations' in cmd) == (method=='ipopt')
        assert '--analytic-work' in cmd and '--tight-work' in cmd
        assert '--seed-directory' not in cmd
    bad = deepcopy(config)
    bad['batches'][-1]['predictor'] = 'ci-ddp-merit'
    with pytest.raises(ValueError, match='independent'):
        runner.validate_protocol('assembly',bad)
    args = SimpleNamespace(**group,backend='ipopt',strict=True,small_barrier=False,seed_directory=tmp_path)
    with pytest.raises(ValueError, match='independent'):
        motion_profile(args,SolverSettings(),240,{})


def test_ipopt_phase_audit_rejects_mismatched_records(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from contact_transfer.full_recording import load_interval
    from report_sequences import read_json
    from replay_sequence import check_update
    folder = ROOT/'records'/'ipopt'
    plan = read_json(folder/'planning.json')
    row = plan['intervals'][5]
    result = load_interval(folder/'interval5.npz', row['endpoints_sha256'])
    check_update(plan,row,result)
    assert row['iterations'] == [20,21] and row['termination'] == 'Solve_Succeeded'
    for change in (dict(ipopt_predictor={}),dict(seed_file_sha256='unexpected'),
                   dict(kkt={**row['kkt'],'stationarity':1.1e-6}),
                   dict(kkt={**row['kkt'],'dual_sign':np.nan}),
                   dict(ipopt_predictor={**row['ipopt_predictor'],'limit':22}),
                   dict(ipopt_predictor={**row['ipopt_predictor'],'cpu_s':1.e6})):
        with pytest.raises(ValueError,match='Unverified IPOPT'):
            check_update(plan,{**row,**change},result)
    rejected = read_json(ROOT/'diagnostics'/'rejected.json')['intervals'][0]
    assert not rejected['passed'] and rejected['kkt']['complementarity'] > plan['tolerance']
    assert rejected['ipopt_predictor']['dual_sha256'] == row['ipopt_predictor']['dual_sha256']
    assert rejected['ipopt_predictor']['primal_sha256'] == row['ipopt_predictor']['primal_sha256']


def test_independent_assembly_records(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from report_sequences import read_json
    from audit_pmi_tasks import compare, write_intervals
    folders = [ROOT/'records'/b for b in ('ci-ddp-merit','ipopt')]
    actual = compare(*folders,'assembly',traces=False)
    stored = read_json(ROOT/'summary.json')
    write_intervals(tmp_path/'intervals.csv',*folders)
    assert (ROOT/'intervals.csv').read_bytes() == (tmp_path/'intervals.csv').read_bytes()
    for folder in folders:
        backend = folder.name
        check = actual[backend]
        assert check.pop('trace_sha256') is None
        assert len(stored[backend].pop('trace_sha256')) == 64
        assert check['execution_passed'] and check['initial_passed'] == 9
        plan = read_json(folder/'planning.json')
        assert plan['strict'] and plan['policy'] == 'compact'
        old = read_json(ROOT.parent/'pmi-strict'/'data'/'assembly'/'after'/backend/'planning.json')
        for i, row in enumerate(plan['intervals']):
            assert not row['failed_attempts'] and 'seed_file_sha256' not in row
            if i != 5:
                assert old['intervals'][i] == row
        row = plan['intervals'][5]
        assert row['tight_work'] and row['analytic_work']
        assert sum(map(len,row['structure']['unresolved_cells'].values())) == 48
        repeated = read_json(ROOT/'repeats.json')[backend]
        assert len(repeated['runs']) == 3
        assert repeated['median_cpu_s'] == np.median([r['total_cpu_s'] for r in repeated['runs']])
        for run in repeated['runs']:
            for field in ('initial_sha256','solution_sha256','primal','dual','objective','iterations','termination'):
                assert row[field] == run[field]
            if backend == 'ipopt':
                assert run['kkt'] == row['kkt']
    assert actual == stored
