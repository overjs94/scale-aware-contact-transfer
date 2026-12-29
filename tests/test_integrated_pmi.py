"""Cold, cache-disabled and warm runs must describe the same solved NLP."""
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

ROOT = Path('docs/validation/pmi-integrated')


@pytest.fixture
def study(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_pmi_integrated
    return benchmark_pmi_integrated


def test_paired_parser_requires_single_worker(study, tmp_path, capsys):
    with pytest.raises(SystemExit) as error:
        study.parse_args(['--task','assembly','--backend','pair','--workers','2','--output',str(tmp_path)])
    assert error.value.code == 2
    assert 'Alternating two solvers requires one worker' in capsys.readouterr().err


def test_independent_partition(study):
    config = study.read_json(study.PROTOCOL)['assembly']
    groups = study.profiles('assembly', config)
    assert sorted(groups) == list(range(9))
    assert [k for k in sorted(groups) if 'ipopt_predictor_iterations' in groups[k]] == [4,5]
    with pytest.raises(ValueError, match='partition'):
        study.profiles('assembly', dict(config, shards=[[0], [0,1,2,3,4,5,6,7,8]]))
    config = study.read_json(Path('docs/validation/pmi-strict/protocol.json'))['panel']
    with pytest.raises(ValueError, match='independent'):
        study.profiles('panel', config)


def test_integrated_archive(study):
    config = study.read_json(study.PROTOCOL)['assembly']
    summary = study.audit(ROOT/'records', 'assembly', config, traces=False)
    saved = study.read_json(ROOT/'summary.json')
    for method in study.METHODS:
        timing = summary['timings'][method]
        assert timing['warm']['hits'] == 5
        assert timing['warm']['derivative_build_cpu_s'] == 0.
        assert timing['disabled']['hits'] == timing['cold']['hits'] == 0
        assert saved['cold_replay'][method]['trace_sha256']
        saved['cold_replay'][method]['trace_sha256'] = None
    assert summary == saved


@pytest.mark.parametrize('field,value', [
    ('derivative_key','0'*64), ('derivative_cache','miss'), ('derivative_build_cpu_s',1.),
    ('initial_sha256','f'*64), ('solution_sha256','1'*64), ('analytic_work',False),
    ('dual',1.1e-6), ('total_cpu_s',-1.),
])
def test_corrupted_warm_study_rejected(study,monkeypatch,field,value):
    config = study.read_json(study.PROTOCOL)['assembly']
    root = ROOT/'records'
    baseline = study.read_json(root/'cold/ipopt/planning.json')
    altered = study.read_json(root/'warm/ipopt/planning.json')
    altered['intervals'][4][field] = value
    monkeypatch.setattr(study, 'read_json', lambda path: altered)
    with pytest.raises(ValueError):
        study.verify_pass(root/'warm/ipopt','assembly',config,'ipopt','warm',baseline)


def test_two_sided_protocol_uses_smaller_bound_and_independent_offsets(study):
    from benchmark_pmi_handover import scenarios
    values = [[dict(rho=3.,scale=[1.]*6)], [dict(rho=2.,scale=[.25]*6)]]
    bound, cases = scenarios(values,(2.,6.))
    assert bound == .5
    a,b = [cases['pulse_'+name]['disturbances'][0] for name in ('positive','negative')]
    assert a.start == 3.75 and a.duration == .5
    assert a.force_world_N[1] == -b.force_world_N[1] == .25
    assert a.scale(4.) == 1. and a.scale(3.5) == 0.
    assert list(cases['offset_positive']) == ['initial_translation_offsets']
    for options in (dict(fraction=1.),dict(offset=np.nan),dict(duration=5.)):
        with pytest.raises(ValueError):
            scenarios(values,(2.,6.),**options)


def test_lift_dwell_rejects_optional_support_and_motion(study):
    from contact_transfer.transfer_lift import lift_dwell
    from contact_transfer.trajectory import Contact
    from contact_transfer.contacts import Capability
    from dataclasses import replace
    c = Contact('tool',np.zeros(3),np.array([0.,0.,1.]),Capability('P',mu=.5,normal_max=10.),
                sticking_steps=(0,1), maintained_steps=(0,1), robot_index=0, frame='tip')
    assert lift_dwell(np.zeros(2),np.zeros(2),[c],2)
    assert not lift_dwell(np.zeros(2),np.ones(2),[c],2)
    assert not lift_dwell(np.zeros(2),np.zeros(2),[replace(c,sticking_steps=(0,))],2)
    assert not lift_dwell(np.zeros(2),np.zeros(2),[replace(c,released_steps=(1,),
                          maintained_steps=(0,),sticking_steps=(0,))],2)


def test_handover_archive(study):
    from contact_transfer.transfer_lift import check_lift_pmi
    folder = ROOT/'handover'
    summary = study.read_json(folder/'summary.json')
    for method in study.METHODS:
        base = folder/method
        plan = study.read_json(base/'planning.json')
        assert plan['planned'] and [r['index'] for r in plan['intervals']] == [0,1,2]
        for k,row in enumerate(plan['intervals']):
            path = base/f'interval{k}.npz'
            assert study.digest(path) == summary['plans'][method]['intervals'][k]
            result = study.load_interval(path,row['initial_sha256'])
            check_lift_pmi(plan, row, result, k == 0)
            assert row['passed'] and row['independent']['passed']
            assert result.objective == row['objective'] and result.primal_residual == row['primal']
            changed = deepcopy(row)
            changed['dual'] = 1.1e-6
            with pytest.raises(ValueError):
                check_lift_pmi(plan, changed, result, k == 0)
        for label, outcome in summary['trials'][method].items():
            replay = study.read_json(base/label/'result.json')
            assert outcome['plan_id'] == replay['plan_id']
            assert outcome['passed'] == replay['execution_passed']
            assert outcome['model'] == replay['compiled_model_sha256']
            assert replay['native_point_mu'] == .8 and replay['attachments'] == []


def test_recorded_feedback_tracks_and_bound(study):
    folder = ROOT/'handover'
    sources = [(folder, .4), (folder/'shorter', .2)]
    table = np.loadtxt(folder/'feedback.csv',delimiter=',',skiprows=1)
    assert table.shape == (4000,10)
    t = table[:,0]
    np.testing.assert_allclose(t, np.arange(2000,6000)*.001,rtol=0.,atol=1.e-12)
    summary = study.read_json(folder/'feedback.json')
    for j,(path,tau) in enumerate(sources):
        report = study.read_json(path/'summary.json')
        assert report['admittance_time_constant_s'] == tau
        config = report['protocol']
        bound = min(cell['rho']*cell['scale'][4] for cells in config['bounds'].values()
                    for cell in cells)
        assert bound == config['common_y_bound_N']
        for i,m in enumerate(study.METHODS):
            assert len(config['bounds'][m]) == 8
            assert all(c['vertices']==64 and c['primal_residual'] <= 2.e-6
                       for c in config['bounds'][m])
            trials = report['trials'][m]
            assert set(trials)=={'nominal','offset_negative','offset_positive','pulse_negative','pulse_positive'}
            for label,r in trials.items():
                result = study.read_json(path/m/label/'result.json')
                assert result['admittance_time_constant_s'] == tau
                assert result['plan_id'] == r['plan_id'] == trials['nominal']['plan_id']
                assert result['execution_passed'] == r['passed']
                if j:
                    study.same(r,baseline['trials'][m][label],('plan_id','model','initial_pose_sha256'))
            pulse = study.read_json(path/m/'pulse_negative/result.json')['external_disturbances'][0]
            assert pulse['force_world_N'] == [0.,-bound*config['fraction'],0.]
            s = (t-pulse['start'])/pulse['duration']
            np.testing.assert_allclose(table[:,1],pulse['force_world_N'][1]*np.where(
                (0 <= s)&(s <= 1),np.sin(np.pi*s)**2,0.),atol=5.e-9)
            record = summary[f'{m}_{tau:g}']
            assert record['trace_sha256']==trials['pulse_negative']['trace']
            assert record['execution_passed']==trials['pulse_negative']['passed']
            col = 2+4*i+2*j
            assert np.isclose(table[:,col].max(),record['peak_moment_Nm'])
            assert np.isclose(table[:,col+1].max(),record['peak_support_N'])
        if j == 0:
            baseline = report
