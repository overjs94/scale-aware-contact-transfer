"""Failure accounting and controller pairing checks use only local test data."""
import json
from pathlib import Path
import shutil

import numpy as np
import pytest


def test_normal_feedback_metric_uses_only_point_axes_and_aligned_times(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from audit_pmi_control import force_metrics
    native = tmp_path/'native'
    native.mkdir()
    rows = [dict(time=t,force_error=[[80.]*6,[99.]*5+[3.],[30.]*5+[-4.]]) for t in (0.,.001)]
    (native/'control.json').write_text(json.dumps(rows))
    result = force_metrics(tmp_path,[1,2],np.array([0.,.001]))
    assert result['point_normal_rmse_by_arm_N']==[3.,4.]
    assert result['point_normal_rmse_N']==pytest.approx(np.sqrt(12.5))
    with pytest.raises(ValueError,match='unaligned'):
        force_metrics(tmp_path,[1,2],np.array([.001,.002]))


def test_pmi_controller_metrics_exclude_finger_and_reject_incomplete_prediction(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from audit_pmi_control import trace_metrics
    native = tmp_path/'native'
    native.mkdir()
    config = dict(torque_integration='pmi',pmi_arms=[0])
    meta = dict(controller_configuration=config,reference_id='test',arm_models=[],joint_names=['a','b'],
                actuator_modes=['torque','position'],contact_settings={})
    np.savez(native/'execution.npz',metadata_json=json.dumps(meta),time=[0.,.001,.002],
             q_reference=np.zeros((3,2)),q=[[1.,7.],[1.,7.],[1.,7.]],torque=[[1.,40.],[3.,20.]])
    report = dict(torque_prediction=[dict(steps=2,observed_steps=1,max_impulse_residual=1e-15)])
    stats = trace_metrics(tmp_path,report,'pmi')
    assert stats['joint_rmse']==1.
    assert stats['torque_increment_rms']==2.
    with pytest.raises(ValueError,match='Wrong torque'):
        trace_metrics(tmp_path,report,'sampled')
    report['torque_prediction'][0]['observed_steps']=0
    with pytest.raises(ValueError,match='Missing'):
        trace_metrics(tmp_path,report,'pmi')


def test_retry_same_interval_only_and_keep_failure_cost(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from retry_sequence import merge_timeouts
    source = Path('docs/validation/integration-65/ci-ddp/contact_pmi')
    first,retry = tmp_path/'initial',tmp_path/'repeat'
    first.mkdir()
    retry.mkdir()
    plan = json.loads((source/'planning.json').read_text())
    success = plan['intervals'][2]
    second = dict(plan,budget=420.,intervals=[success])
    plan['planned'] = False
    failure = dict(success,passed=False,error='RuntimeError: DDP CPU budget exhausted',
                   total_cpu_s=203.,solver_cpu_s=184.)
    plan['intervals'][2] = failure
    for k in range(8):
        shutil.copy(source/f'interval{k}.npz',retry if k==2 else first)
    (first/'planning.json').write_text(json.dumps(plan))
    (retry/'planning.json').write_text(json.dumps(second))
    merge_timeouts(first,[retry],tmp_path/'merged')
    result = json.loads((tmp_path/'merged/planning.json').read_text())
    assert result['planned'] and result['retry_budget']==420.
    assert result['total_cpu_s']==pytest.approx(plan['total_cpu_s']+203.)
    assert result['intervals'][2]['retry']['failed_attempt']==failure
    success['initial_sha256'] = 'changed'
    (retry/'planning.json').write_text(json.dumps(second))
    with pytest.raises(ValueError,match='Unmatched initial'):
        merge_timeouts(first,[retry],tmp_path/'reject')


def test_archived_pmi_pairing_and_budget_accounting(monkeypatch):
    """The compact archive includes costs, solutions and pairwise execution IDs."""
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from audit_pmi_control import budget_comparison, control_signature
    from audit_integration import compare_inputs
    from report_sequences import digest, read_json
    root = Path('docs/validation/pmi-control/data')
    base, treatment, repeat = (root/'contact_coordinate_midpoint',
                               root/'verified-contact_pmi_secant',
                               root/'retry-contact_coordinate_midpoint-2-420')
    audit = read_json(root/'audit.json')
    assert audit['matched_timing']==budget_comparison(base,treatment,repeat)
    diagnostics = read_json(root/'planning-work.json')
    first = read_json(base/'planning.json')
    for folder,entry in zip([base,treatment],audit['trials'],strict=True):
        plan = read_json(folder/'planning.json')
        compare_inputs(first,plan)
        work = diagnostics[plan['configuration_update']]
        assert digest(folder/'planning.json')==work['planning_sha256']
        assert entry['common_work']==work['common_work']
        assert entry['objective']==sum(row['objective'] for row in plan['intervals'])
        assert entry['literal_passed']==sum(row['literal']['passed'] for row in plan['intervals'])
        assert all((folder/f"interval{r['index']}.npz").is_file() for r in plan['intervals'])
        controllers = entry['controllers']
        a,b = controllers['sampled'],controllers['pmi']
        for key in ['reference_id','reference_sha256','time_sha256','physics_sha256']:
            assert a[key]==b[key]
        for key in ['initial_pose_sha256','compiled_model_sha256','scene_sha256','plan_id']:
            assert a['native'][key]==b['native'][key]
        assert control_signature(a['native']['controller_configuration'])==control_signature(
            b['native']['controller_configuration'])
        for key,run in [('sampled','replay'),('pmi','replay_pmi')]:
            record = read_json(folder/run/'result.json')
            assert record['scope']['full_reoptimization']
            assert record['execution_passed']==controllers[key]['execution_passed']
            assert record['native']==controllers[key]['native']
    servo = read_json(root/'servo.json')
    for key in ('execution_sha256','control_sha256'):
        assert servo[key]==audit['trials'][0]['controllers']['sampled'][key]


def test_isolated_timing_checkpoints_use_the_actual_seed(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import compare_pmi_contacts as protocol
    if not hasattr(protocol.signal,'ITIMER_PROF'):
        pytest.skip('POSIX timer required')
    calls=[]
    monkeypatch.setattr(protocol.signal,'signal',lambda *_: None)
    monkeypatch.setattr(protocol.signal,'setitimer',lambda timer,seconds:calls.append(seconds))
    path = tmp_path/'row.json'
    row = protocol.TimedAttempt(path,4.,index=1)
    row.update(nx=12,ng=5,initial_sha256='example')
    assert json.loads(path.read_text())['initial_sha256']=='example'
    row.update(solver_cpu_s=2.)
    assert calls==[4.,0.]
    row.check_budget()
    row.update(solver_cpu_s=4.1)
    with pytest.raises(RuntimeError,match='process CPU limit'):
        row.check_budget()
