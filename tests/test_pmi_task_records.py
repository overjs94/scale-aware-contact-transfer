"""Guard the complete 3-Panda comparisons, including failures and timing scope."""
import importlib
from pathlib import Path
from types import SimpleNamespace

import pytest

from contact_transfer.optimization import SolverSettings

ROOT = Path('docs/validation/pmi-tasks/data')


@pytest.fixture
def audit(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    return importlib.import_module('audit_pmi_tasks')


@pytest.mark.parametrize('task, count', [('box',7),('assembly',9)])
def test_paired_task_records(audit, task, count, tmp_path):
    base = ROOT/task
    ddp, ipopt = base/'ci-ddp-merit', base/'ipopt'
    report = audit.compare(ddp, ipopt, task, traces=False)
    recorded = audit.read_json(base/'summary.json')
    for backend, trial in report.items():
        original = recorded[backend]
        assert len(original.pop('trace_sha256')) == 64
        trial.pop('trace_sha256')
        assert trial == original
        plan = audit.read_json(base/backend/'planning.json')
        assert len(plan['intervals']) == count
        unresolved = {r['index']:sum(map(len,r['structure']['unresolved_cells'].values()))
                      for r in plan['intervals'] if r['structure']['formulation']=='restricted_cito'}
        assert unresolved == ({} if task=='box' else {5:48})
        assert trial['initial_passed'] < count
        assert trial['charged_times']['total_cpu_s'] > trial['accepted_times']['total_cpu_s']
    audit.write_intervals(tmp_path/'table.csv',ddp,ipopt)
    assert (tmp_path/'table.csv').read_text() == (base/'intervals.csv').read_text()


@pytest.mark.parametrize('field', ['initial_sha256', 'work_form', 'integration_scale', 'acceptable_dual'])
def test_pair_rejects_mismatched_inputs(audit, field):
    a,b = [audit.read_json(ROOT/'assembly'/name/'planning.json')
           for name in ('ci-ddp-merit','ipopt')]
    b['intervals'][5][field] = 'changed'
    with pytest.raises(ValueError, match=field):
        audit.check_plans(a,b)


def test_strict_rejections_do_not_count_as_executions(audit):
    for backend in ('ci-ddp-merit','ipopt'):
        source = ROOT/'diagnostics'/backend
        failed, = audit.read_json(source/'strict.json')['intervals']
        accepted = audit.read_json(ROOT/'assembly'/backend/'planning.json')['intervals'][5]
        audit.same(failed, accepted, (*audit.COMPARABLE,'work_form','integration_scale','max_iterations'))
        assert 'acceptable_dual' not in failed and 'error' in failed and not failed['passed']
        assert accepted['acceptable_dual'] == 1.e-3 and accepted['primal'] < 1.e-6
        assert accepted['independent']['residuals']['scc_projection_Ns'] < 2.e-5


def test_compact_unload_preserves_grid_and_backend(audit):
    for backend in ('ci-ddp-merit','ipopt'):
        folder = ROOT/'compact'/backend
        trial = audit.read_json(folder/'planning.json')
        row, = trial['intervals']
        direct = audit.read_json(ROOT/'assembly'/backend/'planning.json')['intervals'][6]
        audit.same(row, direct, ('index','steps','endpoints_sha256','start','end','method','structure'))
        result = audit.load_interval(folder/'interval6.npz', row['endpoints_sha256'])
        audit.check_update(trial,row,result)
        assert len(result.dt) == 64 and row['independent']['passed']
        assert row['nx'] < direct['nx']


def test_numerical_profile_is_opt_in(audit):
    from benchmark_sequence import motion_profile
    defaults = SolverSettings(tolerance=1.e-6)
    row = {}
    args = SimpleNamespace(work_form='bounded-projection', integration_scale=100., acceptable=True)
    profile = motion_profile(args, defaults, 100, row)
    assert profile.pmi_integration_scale == 100 and row['acceptable_dual'] == .001
    assert profile.options['ipopt.acceptable_constr_viol_tol'] == defaults.tolerance
    assert defaults.options == {} and defaults.pmi_work_form == 'direct'
    with pytest.raises(ValueError):
        SolverSettings(pmi_integration_scale=0)
    with pytest.raises(ValueError):
        SolverSettings(pmi_work_form='unbounded')


def test_recorded_repeats_used_replayed_decisions(audit):
    from hashlib import sha256
    import numpy as np
    records = audit.read_json(ROOT/'repeats.json')
    for name, runs in records.items():
        cap = name=='box_cap_check'
        folder = ROOT/'box/ci-ddp-merit' if cap else ROOT/'assembly'/name
        row = audit.read_json(folder/'planning.json')['intervals'][5]
        assert len(runs)==(2 if cap else 3)
        checksum = sha256()
        with np.load(folder/'interval5.npz',allow_pickle=False) as arrays:
            for key in sorted(set(arrays.files)-{'metadata_json'}):
                checksum.update(key.encode())
                checksum.update(np.asarray(arrays[key],dtype='<f8').tobytes())
        for run in runs:
            audit.same(run,row,('initial_sha256','nx','ng','iterations','objective','primal'))
            assert run['decision_sha256']==checksum.hexdigest()


def test_partial_and_tampered_retry_rejected(audit, tmp_path):
    from collect_pmi_sequence import collect
    from contact_transfer.full_recording import write_json

    plan = audit.read_json(ROOT/'box/ci-ddp-merit/planning.json')
    k=3
    row=plan['intervals'][k]
    plan['intervals'][k]=row['failed_attempts'][0]
    write_json(tmp_path/'planning.json',plan)
    with pytest.raises(ValueError, match='partial'):
        collect(tmp_path,[],tmp_path/'out')
    retry=tmp_path/'retry'
    retry.mkdir()
    write_json(retry/'planning.json',dict(plan,intervals=[dict(row,endpoints_sha256='stale')]))
    with pytest.raises(ValueError,match='endpoints_sha256'):
        collect(tmp_path,[retry],tmp_path/'out')
