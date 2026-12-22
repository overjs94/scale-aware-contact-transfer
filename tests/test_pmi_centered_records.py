"""Audit the matched pair and the all-interval experiment separately."""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from contact_transfer.full_recording import load_interval


DATA = Path('docs/validation/pmi-centered/data')
BASE = Path('docs/validation/pmi-scc/data/optimized')
UPDATE = 'contact_pmi_scc_centered'


def read(path):
    return json.loads(path.read_text())


def test_baseline_and_centered_initial_states_and_costs():
    for control in read(DATA/'baseline.json')['intervals']:
        i = control['index']
        old = read(BASE/f'comparison{i}.json')
        new = read(DATA/f'comparison{i}.json')
        assert control['archived_solution_sha256']==sha256((BASE/f'interval{i}.npz').read_bytes()).hexdigest()
        for name in ('initial_sha256','endpoints_sha256','seed_sha256','nx','ng','steps'):
            assert new[name]==old[name]==control[name]
        for report in (old,new):
            assert report['after']['method']=='motion_cost'
            assert report['after']['independent']['passed']
            assert report['after']['passes_scc']
        assert new['after']['peaks']['end_tangent_mm_s'] < old['after']['peaks']['end_tangent_mm_s']
        chart = 'dependent_joint_midpoint_difference_rad'
        assert (new['after']['independent']['contact_chart'][chart]
                < old['after']['independent']['contact_chart'][chart])


def test_replay_plans_match_the_archived_native_inputs():
    base = read(BASE/'result.json')
    stationary = {row['index']:row for row in read(DATA/'stationary.json')['intervals']}
    for experiment,indices in [('matched',[1,2]),('full',list(range(8)))]:
        run = read(DATA/experiment/'result.json')
        scope = run['scope']
        assert scope['archived_indices']==sorted(set(range(8))-set(indices))
        assert set(scope['replacements'])==set(map(str,indices))
        for key in ('case_id','compiled_model_sha256','initial_pose_sha256','timestep',
                    'controller_configuration','contacts_enabled','engine_version'):
            assert run['native'][key]==base['native'][key]
        assert not run['passive_objects']['object_pose_prescribed']
        assert run['passive_objects']['attachments']==[]
        assert run['execution_passed'] and run['task_metrics']['all_tools_released']
        slip = read(DATA/experiment/'slip.json')
        assert slip['plan_id']==run['native']['plan_id'] and slip['window_s']==[4.,13.]
        for i in indices:
            path = DATA/f'interval{i}.npz'
            info = scope['replacements'][str(i)]
            assert info['sha256']==sha256(path.read_bytes()).hexdigest()
            if i in stationary:
                row = stationary[i]
                assert row['passed']
                cost = row['objective']
            else:
                row = read(DATA/f'comparison{i}.json')
                assert row['after']['independent']['passed'] and row['after']['passes_scc']
                cost = row['after']['motion_cost']
            interval = load_interval(path,row['endpoints_sha256'])
            assert interval.configuration_update==info['configuration_update']==UPDATE
            assert interval.objective_mode==info['mode']
            assert np.isfinite(interval.q).all() and interval.objective==cost
            if i==4:
                structure = interval.continuation['structure']
                assert structure['formulation']=='restricted_cito'
                assert len(structure['unresolved_cells'])==4
                assert all(cells==list(range(16)) for cells in structure['unresolved_cells'].values())
