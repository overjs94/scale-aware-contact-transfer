"""Match solver attempts by node, seed, transcription and independent verdict."""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_recording import load_interval


DATA = Path('docs/validation/pmi-stagewise/data')
CENTERED = Path('docs/validation/pmi-centered/data')


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize('i,kind', [(1,'fixed_mode_to'), (4,'restricted_cito')])
def test_paired_plans(i,kind):
    ref = read(DATA/'global'/f'comparison{i}.json')
    assert ref['structure']['formulation']==kind
    for folder in ('global','stagewise','ddp','ddp-stagewise','sparse-kkt','fatrop'):
        row = read(DATA/folder/f'comparison{i}.json')
        for key in ('index','steps','nx','ng','initial_sha256','seed_sha256','endpoints_sha256'):
            assert row[key]==ref[key]
        for key in ('max_num_dir','max_iterations','hessian'):
            assert row['solver'][key]==ref['solver'][key]
        path = DATA/folder/f'interval{i}.npz'
        if 'cpu_lower_bound_s' in row:
            assert row['cpu_lower_bound_s']==row['solver']['hard_cpu_s']==420.
            assert row['rejection']=='Process CPU limit' and not row['accepted']
        else:
            assert row['solver_cpu_s']>0
        if not row.get('accepted',True):
            assert row['rejection'] and 'after' not in row and not path.exists()
            continue
        result = load_interval(path,row['endpoints_sha256'])
        assert result.continuation['interval_backend']==row['solver']['backend']
        assert result.continuation.get('interval_derivatives','global')==row['solver'].get('derivatives','global')
        assert row['structure']==ref['structure']
        assert row['after']['independent']['passed'] and row['after']['passes_scc']
        assert result.configuration_update=='contact_pmi_scc_centered'
        assert result.objective_mode=='motion_cost'
        np.testing.assert_allclose(result.objective,row['after']['motion_cost'],atol=1.e-12,rtol=0.)


def test_release_only():
    old = read(CENTERED/'full/result.json')
    new = read(DATA/'release/result.json')
    pair = read(DATA/'release/pair.json')
    assert new['native']['controller_configuration'].pop('release_duration_s')==.12
    assert old['native']==new['native']
    assert new['native']['plan_id']==pair['plan_id']
    assert old['execution_passed'] and new['execution_passed']
    assert new['maintained_contact_fraction']==old['maintained_contact_fraction']
    assert [e['samples'] for e in old['effort_limit_events']]==[12,12]
    assert pair['first_effort_difference_s']==25.001
    assert not new['effort_limit_events'] and not pair['after']['effort_limit_events']
    assert max(d['peak_Nm'] for d in pair['after']['drivers'].values())<1.1


@pytest.mark.parametrize('folder,swapped',[('replay',(1,4)),('all-moving',(1,2,3,4))])
def test_replayed_interval_hashes(folder,swapped):
    report = read(DATA/folder/'result.json')
    slip = read(DATA/folder/'slip.json')
    assert report['native']['plan_id']==slip['plan_id']
    pair = read(DATA/'release/result.json')
    assert report['native']['plan_id'] != pair['native']['plan_id']
    for key in ('compiled_model_sha256','initial_pose_sha256','timestep','engine_version',
                'case_id','controller_configuration'):
        assert report['native'][key]==pair['native'][key]
    for i in range(8):
        source = DATA/'stagewise' if i in swapped else CENTERED
        digest = sha256((source/f'interval{i}.npz').read_bytes()).hexdigest()
        assert report['scope']['replacements'][str(i)]['sha256']==digest
    assert report['passive_objects']['attachments']==[]
    assert not report['passive_objects']['object_pose_prescribed']
    assert report['execution_passed'] and report['task_metrics']['all_tools_released']
