"""Match both derivative paths by their inputs and the physical data actually replayed."""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_recording import load_interval


DATA = Path('docs/validation/pmi-implicit-sx/data')
PREVIOUS = Path('docs/validation/pmi-riccati/data')
CENTERED = Path('docs/validation/pmi-centered/data')
MOTION = DATA/'ddp-a-implicit-sx'


def read(path):
    return json.loads(path.read_text())


def checked_run(folder, idx, reference, backend, derivatives):
    row = read(folder/f'comparison{idx}.json')
    for key in ('index', 'steps', 'nx', 'ng', 'initial_sha256', 'seed_sha256', 'endpoints_sha256',
                'structure'):
        assert row[key] == reference[key]
    assert row['solver'] == {**reference['solver'], 'backend': backend, 'derivatives': derivatives}
    assert row['accepted'] and row['after']['independent']['passed'] and row['after']['passes_scc']
    assert 0. < row['derivative_build_cpu_s'] < row['solver_cpu_s']
    assert row['solver_wall_s'] > 0.
    plan = load_interval(folder/f'interval{idx}.npz', row['endpoints_sha256'])
    assert plan.configuration_update == 'contact_pmi_scc_centered'
    assert plan.continuation['interval_backend'] == backend
    assert plan.continuation['interval_derivatives'] == derivatives
    assert plan.objective_mode == 'motion_cost'
    assert plan.objective == row['after']['motion_cost']
    if backend == 'ci-ddp-merit':
        phase = row['phase_cpu_s']
        assert set(phase) == {'jacobian', 'hessian', 'direction', 'line_search'}
        assert min(phase.values()) > 0.
        assert sum(phase.values())+row['derivative_build_cpu_s'] <= row['solver_cpu_s']
        last = row['riccati']['termination']
        assert last['stop'] == 'strict'
        assert max(last[k] for k in ('primal','dual','slack','complementarity')) <= row['solver']['tolerance']
    return row


@pytest.mark.parametrize('solver,backend', [('ddp','ci-ddp-merit'), ('ipo','ipopt')])
def test_landing_derivative_pairs(solver, backend):
    ref = read(PREVIOUS/'comparison4.json')
    assert ref['structure']['formulation'] == 'restricted_cito'
    costs = []
    for mode in ('stagewise', 'implicit-sx'):
        trials = [checked_run(DATA/f'{solver}-{repeat}-{mode}', 4, ref, backend, mode)
                  for repeat in ('a', 'b')]
        assert trials[0]['iterations'] == trials[1]['iterations']
        assert trials[0]['after']['motion_cost'] == trials[1]['after']['motion_cost']
        costs.append(trials[0]['after']['motion_cost'])
    np.testing.assert_allclose(*costs, rtol=0., atol=1.e-8)


@pytest.mark.parametrize('idx', [1, 2, 3, 4])
def test_implicit_sx_matches_motion_decisions(idx):
    ref = read(PREVIOUS/f'comparison{idx}.json')
    row = checked_run(MOTION, idx, ref, 'ci-ddp-merit', 'implicit-sx')
    assert ref['iterations'] == row['iterations']
    with np.load(PREVIOUS/f'interval{idx}.npz') as a, np.load(MOTION/f'interval{idx}.npz') as b:
        assert set(a.files) == set(b.files)
        for name in a.files:
            if name != 'metadata_json':
                np.testing.assert_allclose(a[name], b[name], atol=1.e-8, rtol=0.)


def test_implicit_sx_replay_matches_plan_and_controller():
    before = read(PREVIOUS/'replay/result.json')
    run = read(DATA/'replay/result.json')
    for key in ('compiled_model_sha256', 'initial_pose_sha256', 'case_id', 'timestep',
                'contacts_enabled', 'engine_version', 'controller_configuration'):
        assert run['native'][key] == before['native'][key]
    for idx in range(8):
        folder = MOTION if idx in (1, 2, 3, 4) else CENTERED
        plan = folder/f'interval{idx}.npz'
        assert run['scope']['replacements'][str(idx)]['sha256'] == sha256(plan.read_bytes()).hexdigest()
    assert run['execution_passed'] and run['task_metrics']['all_tools_released']
    assert run['passive_objects']['attachments'] == []
    assert not run['passive_objects']['object_pose_prescribed']
    assert run['passive_objects']['object_equality_constraints_used'] == 0
    assert not run['effort_limit_events']
    slip = read(DATA/'replay/slip.json')
    assert slip['plan_id'] == run['native']['plan_id'] and slip['window_s'] == [4., 13.]
    assert run['task_metrics']['placed_on_jig']
    assert run['task_metrics']['jig_support_final_N'][2] == pytest.approx(run['task_metrics']['object_weight_N'])
    assert run['maintained_contact_fraction'] == dict(edge_grip=1., under_left=1., under_right=1.)
    assert run['minimum_actuator_margin_Nm'] > 0.
    assert len(slip['tools']) == 2
    for sample in slip['tools'].values():
        assert sample['loaded_cells'] == slip['total_cells'] == 9000
        assert 0. <= sample['cumulative_mm'] < 0.11
