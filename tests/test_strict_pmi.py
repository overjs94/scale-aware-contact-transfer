"""Strict PMI requires actual optimizer exits, unaltered grids and matched warm starts."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.optimization import SolverSettings

ROOT = Path('docs/validation/pmi-strict')


@pytest.fixture
def runner(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_strict_pmi
    return benchmark_strict_pmi


@pytest.mark.parametrize('backend,ok', [('ipopt','Solve_Succeeded'), ('ci-ddp-merit','strict')])
def test_rejects_early_exit_or_excess_dual(runner, backend, ok):
    from benchmark_sequence import strict_status
    plan = dict(tolerance=1e-6, backend=backend)
    row = dict(index=2,termination=ok,dual=1e-6)
    strict_status(plan,row)
    for bad in (dict(termination='Solved_To_Acceptable_Level'),dict(termination='acceptable'),
                dict(acceptable_dual=1e-3),dict(dual=1.001e-6),dict(dual=np.nan),
                dict(unscaled_dual=1.01e-6)):
        with pytest.raises(ValueError, match='Strict convergence'):
            strict_status(plan,{**row,**bad})


def test_tight_work_does_not_change_solver_tolerance(runner):
    from benchmark_sequence import motion_profile
    settings = SolverSettings(tolerance=1e-6, options={'ipopt.acceptable_iter':0})
    row = {}
    out = motion_profile(SimpleNamespace(tight_work=True, small_barrier=True),settings,240,row)
    assert out.pmi_tight_work and not settings.pmi_tight_work
    assert out.tolerance == settings.tolerance and out.acceptance_tolerance == settings.acceptance_tolerance
    assert out.options['ipopt.acceptable_iter'] == 0 and out.options['ipopt.bound_relax_factor'] == 0
    assert row == dict(tight_work=True, small_barrier=True)


def test_protocol_covers_each_interval_once(runner, tmp_path):
    for task, config in runner.read_json(runner.PROTOCOL).items():
        runner.validate_protocol(task, config)
        cmd = runner.command(task, 'ipopt', tmp_path, indices=config['dwell'],policy='auto')
        assert '--strict' in cmd and '--acceptable' not in cmd and '--matched-pmi' in cmd
        wrong = deepcopy(config)
        wrong['batches'].append(wrong['batches'][0])
        with pytest.raises(ValueError, match='coverage'):
            runner.validate_protocol(task,wrong)
        bad = deepcopy(config)
        bad['batches'][0]['predictor']='ipopt'
        with pytest.raises(ValueError, match='shared initialization'):
            runner.validate_protocol(task,bad)


def test_block_expansion_checks_impulses_and_torque(runner):
    from audit_pmi_dwell import check_expansion
    counts = [2,1]
    result = SimpleNamespace(objective_mode='fixed_mode_dwell', v=np.zeros((4,1)),
        continuation=dict(dwell_block_sizes=counts), dt=np.ones(3), q=np.ones((4,1)),
        tau=np.array([[1],[1],[2]]), impulses={'p':np.array([[4],[4],[5]])})
    check_expansion(result, counts)
    for field in ('v','dt','q','tau','impulses'):
        bad = deepcopy(result)
        array = bad.impulses['p'] if field=='impulses' else getattr(bad,field)
        array[1] += 1
        with pytest.raises(ValueError,match='[Dd]well'):
            check_expansion(bad, counts)
    with pytest.raises(ValueError):
        check_expansion(result,[1,2])


@pytest.mark.parametrize('task', ['panel','box','assembly'])
def test_before_after_records(runner, task):
    from audit_pmi_dwell import audit, predictor_cost
    from audit_pmi_tasks import check_plans
    base = ROOT/'data'/task
    actual = audit(base/'before',base/'after',task,predictors=base/'predictors',traces=False)
    recorded = runner.read_json(base/'summary.json')
    config = runner.read_json(runner.PROTOCOL)[task]
    for label in ('before','after'):
        plans = [runner.read_json(base/label/m/'planning.json') for m in runner.METHODS]
        for method, plan in zip(runner.METHODS,plans,strict=True):
            trial = actual[label][method]
            assert trial.pop('trace_sha256') is None
            assert len(recorded[label][method].pop('trace_sha256')) == 64
            assert trial['initial_passed'] == runner.CASES[task]
            assert sorted(map(int, actual['dwell'][method]['grids'])) == config['dwell']
            assert trial['including_initialization']['total_cpu_s'] >= plan['total_cpu_s']
            for row in plan['intervals']:
                assert row['failed_attempts'] == []
                if row['structure']['formulation']=='restricted_cito':
                    assert row['seed_file_sha256']
                    assert row['independent']['residuals']['scc_projection_Ns'] <= 2e-5
        for key in ('seed_file_sha256','tight_work','small_barrier','analytic_work','dwell_block_sizes'):
            copy = deepcopy(plans[0])
            copy['intervals'][0][key] = 'changed'
            with pytest.raises(ValueError,match=key):
                check_plans(copy,plans[1])
        if task != 'box':
            with pytest.raises(ValueError, match='Missing predictor'):
                predictor_cost(plans[0],None)
    assert actual == recorded


def test_strict_insertion_record_cannot_be_mislabelled(runner):
    from replay_sequence import check_update
    from contact_transfer.full_recording import load_interval
    directory = ROOT/'data'/'assembly'/'after'/'ci-ddp-merit'
    plan = runner.read_json(directory/'planning.json')
    row = plan['intervals'][5]
    result = load_interval(directory/'interval5.npz',row['endpoints_sha256'])
    assert row['tight_work'] and row['small_barrier']
    assert result.continuation['friction_work_Nm'] == [1e-10]
    assert result.friction_speed_smoothing == 1e-9
    assert sum(map(len,row['structure']['unresolved_cells'].values())) == 48
    check_update(plan,row,result)
    with pytest.raises(ValueError, match='contact profile'):
        check_update(plan,{**row,'tight_work':False},result)
    result.primal_residual = 1.1e-6
    with pytest.raises(ValueError, match='primal'):
        check_update(plan,row,result)


def test_assembler_refuses_overlapping_or_missing_intervals(runner, tmp_path):
    source = ROOT/'data'/'panel'/'after'/'ipopt'
    raw = runner.read_json(source/'planning.json')
    raw['max_motion_iterations'] = raw.pop('initial_max_motion_iterations')
    part = tmp_path/'part'
    part.mkdir()
    raw['intervals'] = raw['intervals'][:4]
    runner.write_json(part/'planning.json',raw)
    for batches in ([part],[part,part]):
        with pytest.raises(ValueError,match='overlapping'):
            runner.assemble(batches,tmp_path/'out')
    bad = deepcopy(raw)
    bad['strict'] = False
    runner.write_json(part/'planning.json',bad)
    with pytest.raises(ValueError,match='Strict matched'):
        runner.assemble([part],tmp_path/'out')


def test_analytic_work_is_a_separate_unseeded_trial(runner):
    from audit_pmi_tasks import audit_trial
    from report_sequences import digest
    folder = ROOT/'analytic'/'ci-ddp-merit'
    plan, report = audit_trial(folder,'assembly','ci-ddp-merit',traces=False)
    primary = runner.read_json(ROOT/'data'/'assembly'/'after'/'ci-ddp-merit'/'planning.json')
    assert plan['strict'] and plan['policy'] == 'compact' and report['execution_passed']
    assert len((folder/'trace.sha256').read_text().split()[0]) == 64
    for i, row in enumerate(plan['intervals']):
        if i != 5:
            assert row == primary['intervals'][i]
    row = plan['intervals'][5]
    assert row['analytic_work'] and row['tight_work'] and 'seed_file_sha256' not in row
    assert row['termination'] == 'strict' and row['failed_attempts'] == []
    logs = ROOT/'analytic'/'diagnostics'
    rejected = runner.read_json(logs/'ipopt-analytic.json')['intervals'][0]
    assert not rejected['passed'] and rejected['initial_sha256'] == row['initial_sha256']
    warm = runner.read_json(logs/'ipopt-precise.json')['intervals'][0]
    assert not warm['passed'] and warm['seed_file_sha256'] == digest(logs/'seed'/'interval5.npz')
    with np.load(logs/'seed'/'interval5.npz') as seed, np.load(folder/'interval5.npz') as output:
        assert set(seed.files) == set(output.files)
        for key in set(seed.files) - {'metadata_json'}:
            np.testing.assert_array_equal(seed[key], output[key])
