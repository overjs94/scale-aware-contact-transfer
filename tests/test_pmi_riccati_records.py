"""Re-evaluate the Newton equations and check the provenance of replayed intervals."""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_recording import load_interval
from tools.audit_riccati import audit


DATA = Path('docs/validation/pmi-riccati/data')
REFERENCE = Path('docs/validation/pmi-stagewise/data')
CENTERED = Path('docs/validation/pmi-centered/data')


def read(file):
    return json.loads(file.read_text())


@pytest.mark.parametrize('idx', [1, 4])
def test_first_newton_step(idx):
    recorded = read(DATA/f'metric{idx}.json')
    trial = audit(DATA/f'linearization{idx}.npz', recorded['reg'])
    baseline = read(REFERENCE/'ddp-stagewise'/f'comparison{idx}.json')
    assert trial['variables'] == baseline['nx']
    # Different BLAS and SVD implementations can change even the rank
    # decision in the old sweep. Only impose the new method's contract.
    assert trial['prox']['stationarity'] < 1.e-7
    assert trial['prox']['shifted_equality'] < 1.e-10
    assert trial['prox']['dual_shift'] == recorded['prox']['dual_shift']
    assert 0. < trial['prox']['equality'] < 1.e-5


@pytest.mark.parametrize('idx', [1, 2, 3, 4])
@pytest.mark.parametrize('folder,backend', [(DATA/'prox', 'ci-ddp-prox'), (DATA, 'ci-ddp-merit')])
def test_matching_transcription_and_riccati_diagnostics(idx, folder, backend):
    trial = read(folder/f'comparison{idx}.json')
    ref = read(REFERENCE/'stagewise'/f'comparison{idx}.json')
    for key in ('index', 'steps', 'nx', 'ng', 'initial_sha256', 'seed_sha256', 'endpoints_sha256'):
        assert trial[key] == ref[key]
    assert trial['solver'] == {**ref['solver'], 'backend': backend}
    path = folder/f'interval{idx}.npz'
    if idx == 2 and backend == 'ci-ddp-prox':
        assert not trial['accepted'] and not path.exists()
        assert trial['last_iterate']['it'] == trial['solver']['max_iterations']
        assert trial['last_iterate']['primal'] > trial['solver']['tolerance']
        return
    assert trial['accepted'] and trial['solver_cpu_s'] > 0
    assert trial['structure'] == ref['structure']
    assert trial['after']['passes_scc'] and trial['after']['independent']['passed']
    plan = load_interval(path, trial['endpoints_sha256'])
    assert plan.configuration_update == 'contact_pmi_scc_centered'
    assert plan.continuation['interval_backend'] == backend
    assert plan.continuation['interval_derivatives'] == 'stagewise'
    assert plan.objective_mode == 'motion_cost'
    record = trial['riccati']
    assert record == plan.continuation['riccati']
    assert max(record['peak_linear_primal'], record['peak_linear_dual']) <= 1.e-7
    last = record['termination']
    assert last['stop'] in ('strict', 'acceptable')
    assert [last['it']] == trial['iterations']
    assert max(last['primal'], last['slack']) <= trial['solver']['tolerance']
    assert max(last['dual'], last['complementarity']) <= (
        1.e-4 if last['stop'] == 'acceptable' else trial['solver']['tolerance'])
    np.testing.assert_allclose([last['cost'], plan.objective], trial['after']['motion_cost'],
                               rtol=0., atol=1.e-12)


def test_replay_matches_all_eight_sources_with_fixed_controller():
    trial = read(DATA/'replay/result.json')
    ref = read(REFERENCE/'all-moving/result.json')
    assert trial['native']['plan_id'] != ref['native']['plan_id']
    for key in ('compiled_model_sha256', 'initial_pose_sha256', 'timestep',
                'engine_version', 'case_id', 'controller_configuration'):
        assert trial['native'][key] == ref['native'][key]
    for idx in range(8):
        moving = idx in (1, 2, 3, 4)
        plan = (DATA if moving else CENTERED)/f'interval{idx}.npz'
        info = trial['scope']['replacements'][str(idx)]
        assert info['sha256'] == sha256(plan.read_bytes()).hexdigest()
        if moving:
            assert info['backend'] == 'ci-ddp-merit'
    assert trial['passive_objects']['attachments'] == []
    assert not trial['passive_objects']['object_pose_prescribed']
    assert trial['execution_passed'] and trial['task_metrics']['all_tools_released']
    slip = read(DATA/'replay/slip.json')
    assert slip['plan_id'] == trial['native']['plan_id']
    assert slip['window_s'] == [4., 13.]
    assert len(slip['tools']) == 2 and all(x['coverage'] == 1. for x in slip['tools'].values())


@pytest.mark.parametrize('idx', [1, 2, 3, 4])
@pytest.mark.parametrize('first,second', [(REFERENCE/'stagewise', DATA/'ipopt'),
                                          (DATA, DATA/'repeat')])
def test_repeated_plan_matches_first_trial(idx, first, second):
    a, b = [read(folder/f'comparison{idx}.json') for folder in (first, second)]
    for key in ('steps', 'nx', 'ng', 'initial_sha256', 'seed_sha256', 'endpoints_sha256',
                'structure', 'solver', 'iterations'):
        assert a[key] == b[key]
    assert b['accepted'] and b['after']['independent']['passed'] and b['after']['passes_scc']
    assert b['solver_cpu_s'] > 0 and b['solver_wall_s'] > 0
    assert a['after']['motion_cost'] == b['after']['motion_cost']
    with np.load(first/f'interval{idx}.npz') as ref, np.load(second/f'interval{idx}.npz') as again:
        assert set(ref.files) == set(again.files)
        for name in ref.files:
            if name != 'metadata_json':
                np.testing.assert_array_equal(ref[name], again[name])
