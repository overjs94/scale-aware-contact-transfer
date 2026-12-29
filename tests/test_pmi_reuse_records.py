"""The reuse benchmark must resolve every trial to the independently audited plan."""
from hashlib import sha256
import json
from pathlib import Path

import pytest


ROOT = Path('docs/validation')


@pytest.mark.parametrize('name,archive', [('ci-ddp-merit', 'ddp'), ('ipopt', 'ipo')])
def test_reuse_trials_match_archived_landing(name, archive, monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from benchmark_pmi_reuse import averages

    folder = ROOT/'pmi-implicit-sx/data'/f'{archive}-a-implicit-sx'
    original = json.loads((folder/'comparison4.json').read_text())
    digest = sha256((folder/'interval4.npz').read_bytes()).hexdigest()
    report = json.loads((ROOT/'pmi-reuse/reuse4.json').read_text())[name]
    for key in ('solver', 'initial_sha256', 'seed_sha256', 'endpoints_sha256', 'nx', 'ng',
                'index', 'steps', 'structure'):
        assert report['problem'][key] == original[key]
    if archive == 'ddp':
        replay = json.loads((ROOT/'pmi-implicit-sx/data/replay/result.json').read_text())
        assert replay['execution_passed'] and replay['scope']['replacements']['4']['sha256'] == digest
    trials = report['trials']
    assert len(trials) == 10
    for order, schedule in [('A', ['miss', 'hit', 'disabled', 'disabled', 'hit']),
                            ('B', ['miss', 'disabled', 'hit', 'hit', 'disabled'])]:
        batch = [trial for trial in trials if trial['order'] == order]
        assert [t['number'] for t in batch] == list(range(5))
        assert [t['derivative_cache'] for t in batch] == schedule
        for t in batch:
            assert t['validated'] and t['plan_sha256'] == digest
            assert t['cost'] == original['after']['motion_cost']
            assert t['scc'] == original['after']['scc']
            assert t['iterations'] == original['iterations']
            assert t['solve_wall_s'] >= t['solver_wall_s'] > 0.
            assert 0. < t['derivative_build_cpu_s'] + t['derivative_lookup_cpu_s'] < t['solver_cpu_s']
            if t['derivative_cache'] == 'disabled':
                assert t['derivative_key'] is None and t['derivative_lookup_cpu_s'] == 0.
            else:
                assert t['derivative_key'] == batch[0]['derivative_key']
                assert len(t['derivative_key']) == 64 and t['derivative_lookup_cpu_s'] > 0.
            if t['derivative_cache'] == 'hit':
                assert t['derivative_build_cpu_s'] == 0.
            else:
                assert t['derivative_build_cpu_s'] > 0.
    assert averages(trials) == report['means']
