"""PD inverse, physical margin checks and paired Sec. III-B controls."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.servo_reserve import ServoReserve
from contact_transfer.source_transfer import refine_source_and_transfer
from contact_transfer.transfer_lift import GuardedLiftAdmittance


@pytest.fixture
def study(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_lift_margin
    return benchmark_lift_margin


@pytest.fixture
def servo():
    # Joint 0 is torque mode and 2 is passive. Actuator and joint order differ.
    model = SimpleNamespace(actuator_forcelimited=np.array([1,1,0]),
        actuator_ctrllimited=np.array([1,1,1]),
        actuator_gainprm=np.array([[20.],[10.],[1.]]),
        actuator_biasprm=np.array([[0.,-20.,-3.],[0.,-10.,-2.],[0.,0.,0.]]),
        actuator_ctrlrange=np.array([[-2.,2.],[-2.,2.],[-9.,9.]]),
        actuator_forcerange=np.array([[-4.,6.],[-2.,3.],[0.,0.]]))
    return SimpleNamespace(model=model,actuator_joint_indices=np.array([0,1,3]),
                           actuator_modes=['torque','position','passive','position'],
                           actuators=np.array([2,1,0]))


def test_servo_inverse_signed_bounds_and_velocity(servo):
    guard=ServoReserve(servo,knee_fraction=.8,limit_fraction=.95)
    q=np.array([0.,.4,0.,.1])
    v=np.array([0.,.2,0.,-.15])
    ref=np.array([3.,.5,0.,.1])
    np.testing.assert_array_equal(guard.apply(q,v,ref),ref)
    ref[[1,3]]=[-1.,1.]
    a=guard.apply(q,v,ref)
    np.testing.assert_array_equal(a[[0,2]],ref[[0,2]])
    np.testing.assert_array_equal(ref[[1,3]],[-1.,1.])
    applied=np.array([10.,20.])*(a-q)[[1,3]]-np.array([2.,3.])*v[[1,3]]
    np.testing.assert_allclose(applied,[-1.9,5.7],atol=1.e-9)
    assert guard.summary()['affected_samples']==[1,1]
    # Never hide infeasibility by sending an out-of-range setpoint.
    v[1]=100.
    with pytest.raises(RuntimeError,match='incompatible'):
        guard.apply(q,v,ref)


@pytest.mark.parametrize('knee,limit',[(0.,.9),(.9,.9),(.8,1.),(.7,np.nan)])
def test_bad_reserve_rejected(servo,knee,limit):
    with pytest.raises(ValueError):
        ServoReserve(servo,knee_fraction=knee,limit_fraction=limit)


def test_last_loaded_reference_and_release():
    c=object.__new__(GuardedLiftAdmittance)
    c.plan=SimpleNamespace(reactions=np.zeros((4,3,6)))
    c.centres=np.array([.25,.75,1.,1.5])
    c.release=1.
    c.last_loaded=1
    c.plan.reactions[1,2,5]=-3.
    assert c.reaction_reference(.999)[2,5]==-3.
    assert c.reaction_reference(1.)[2,5]==0.
    assert c.reaction_reference(1.001)[2,5]==0.


def test_effort_check_includes_initialization_and_final_step(study):
    robot=SimpleNamespace(effort=np.array([10.,20.]))
    p=SimpleNamespace(case=SimpleNamespace(rby=robot,panda=robot))
    trace=SimpleNamespace(torque=np.zeros((8,4)),time=np.arange(9),
                          metadata=dict(joint_names=list('abcd')))
    assert study.joint_check(p,trace)['passed']
    trace.torque[0,0]=-10.
    trace.torque[-1,-1]=20.
    result=study.joint_check(p,trace)
    assert result['saturated_samples']==[1,0,0,1] and not result['passed']
    trace.torque[5,2]=np.nan
    with pytest.raises(ValueError):
        study.joint_check(p,trace)


def test_nominal_keeps_refinement_and_independent_certificate(study):
    cfg=study.config('on')
    assert dict(cfg,source_robustness=False)==study.config('off')
    path=Path('src/contact_transfer/scenarios/mobile_panel/source_contacts.json')
    a,b=[refine_source_and_transfer(path,robustness_enabled=flag) for flag in (True,False)]
    assert a['source_balance_cases']==64 and b['source_balance_cases']==1
    assert a['source_optimized_rho']==pytest.approx(a['source_rho_after'],abs=1.e-6)
    assert b['source_optimized_rho'] is None and b['source_status']=='nominal_balance'
    assert b['source_rho_after']>0 and b['source_refinement_enabled']
    assert a['effective_source_refinement']==b['effective_source_refinement']
    for r in (a,b):
        assert r['source_certificate'] and not r['source_forces_transferred']
        np.testing.assert_allclose(r['target_positions_m'],
                                   np.array(r['source_positions_after_m'])*r['source_to_target_scale'])
    with pytest.raises(ValueError):
        refine_source_and_transfer(path,robustness_enabled='off')


def test_common_force_uses_all_plans_all_cells(study):
    row=dict(scale=[1.,1.,1.,1.,2.,3.],vertices=64,primal_residual=0.)
    bounds={k:dict(window_s=[2.,6.],bounds={m:[dict(row,cell=i,rho=4.) for i in range(2)]
                    for m in study.METHODS}) for k in study.MODES}
    bounds['off']['bounds']['ipopt'][1]['rho']=2.
    spec=dict(fraction=.75,start_s=4.,duration_s=.5)
    limits,cases=study.force_cases(bounds,spec)
    np.testing.assert_array_equal(limits,[2.,4.,6.])
    assert len(cases)==7 and not cases['nominal']
    for i,name in enumerate('xyz'):
        for sign,tag in ((1,'positive'),(-1,'negative')):
            p,=cases[name+'_'+tag]['disturbances']
            assert p.start==4. and p.duration==.5
            np.testing.assert_array_equal(p.force_world_N,sign*.75*limits[i]*np.eye(3)[i])
    with pytest.raises(ValueError):
        study.force_cases(bounds,dict(spec,start_s=5.9))
    changed=deepcopy(bounds)
    changed['on']['bounds']['ci-ddp-merit'][0]['primal_residual']=.01
    with pytest.raises(ValueError):
        study.force_cases(changed,spec)


def test_back_calculation_uses_previous_rejection_without_windup(servo):
    servo.model.opt=SimpleNamespace(timestep=.001)
    guard=ServoReserve(servo,knee_fraction=.9,limit_fraction=.98,
                       back_calculation_s=.004,recovery_s=1.)
    ref=np.array([1.,1.,0.,0.])
    q=np.zeros_like(ref)
    first=guard.apply(q,q,ref)
    np.testing.assert_allclose(guard.offset, .25*(first-ref)[[1,3]])
    assert guard.offset[0]<0
    for _ in range(100):
        target=guard.apply(q,q,ref)
        assert 0 < 10.*target[1] < 3.
    assert abs(guard.offset[0])<1.
    # When the servo no longer needs limiting the correction decays.
    previous=guard.offset.copy()
    ref[1]=-previous[0]
    guard.apply(q,q,ref)
    np.testing.assert_allclose(guard.offset,.999*previous)
    with pytest.raises(ValueError):
        ServoReserve(servo,knee_fraction=.9,limit_fraction=.98,
                     back_calculation_s=.0001,recovery_s=.5)


def test_disturbance_comparison_requires_same_model_and_pose_within_treatment(study):
    cases={'nominal':{},'positive':{}}
    rows={k:{m:{key:dict(initial_pose=k,plan_id=k+m,model='robot') for key in cases}
              for m in study.METHODS} for k in study.MODES}
    study.verify_pairs('ablation',rows,cases)
    for field in ('initial_pose','model','plan_id'):
        corrupted=deepcopy(rows)
        corrupted['off']['ipopt']['positive'][field]='changed'
        with pytest.raises(ValueError,match='Unmatched'):
            study.verify_pairs('ablation',corrupted,cases)
    del rows['off']['ipopt']['positive']
    with pytest.raises(ValueError,match='Missing'):
        study.verify_pairs('ablation',rows,cases)


def test_contact_windows_separate_pulse_from_prior_gaps_and_planned_release(study):
    from lift_contact_windows import split_windows,contact_flags
    f=np.ones((8001,4),dtype=bool)
    f[2000,3]=False
    f[4000,1:]=False
    f[4500,0]=False
    f[6000:,3]=False
    windows=split_windows(f,4000,4500)
    assert [w['ticks'] for w in windows.values()]==[1,1,1,0]
    assert windows['pulse']['missed']==[0,1,1,1]
    assert windows['post']['first_missing_tick']==4500
    panel,tip='panel_collision_0','panda_tool_collision_0'
    pairs=np.array([[panel,tip],[tip,panel],[tip,panel],[tip,'floor']])
    forces=np.zeros((4,6))
    forces[:,3]=[.001,2.,.0009,1.]
    flags=contact_flags(pairs,np.arange(4)*.001,forces,4,.001)
    np.testing.assert_array_equal(flags[:,3],[True,True,False,False])
    assert flags.sum()==2


def test_no_demand_for_an_unloaded_support():
    from contact_transfer.transfer_lift import LiftAdmittance
    c=object.__new__(GuardedLiftAdmittance)
    c.plan=SimpleNamespace(reactions=np.zeros((4,3,6)))
    c.centres=np.array([.25,.75,1.,1.5])
    c.release=1.
    c.time_constant_s=.2
    c.last_loaded=1
    c.normal=np.array([0.,0.,-1.])
    c.floor=8.
    c.offset=np.zeros((2,3))
    c.plan.reactions[1,2,3:]=[1.,2.,-3.]
    model=SimpleNamespace(opt=SimpleNamespace(timestep=.001))
    empty=SimpleNamespace(ncon=0)
    c.observe(None,model,empty,.9)
    np.testing.assert_allclose(c.offset[1], [0.,0.,8*.003*.001/1.005],atol=1.e-16)
    prior=c.offset.copy()
    c.observe(None,model,empty,c.release)
    np.testing.assert_allclose(c.offset,prior/1.005)
    # Feedforward uses the original full reaction, even for the guarded controller.
    np.testing.assert_array_equal(c.reaction_reference(.9)[2,3:],[1.,2.,-3.])
    assert LiftAdmittance.reaction_reference(c,.9)[2,5]>-3.


def test_controller_diagnostic_traces(study):
    d=study.STUDY.parent
    rows=study.read_json(d/'controller.json')
    with np.load(d/'controller.npz',allow_pickle=False) as arrays:
        for key,row in rows.items():
            study.same(row,rows['prior'],('model','plan_id','initial_pose'))
            t=abs(arrays[key+'_elbow_Nm'])
            assert t.shape==(8000,)
            assert t.max()==row['peak_applied_Nm']
            assert int(sum(t>=10.-1e-7))==row['at_urdf_limit']
            assert int(sum(t>9.79999))==row['samples_above_9_79999_Nm']
            assert arrays[key+'_normal_N'].shape==(4000,)
            assert arrays[key+'_grip_Nm'].shape==(6001,)
    assert rows['guarded']['peak_before_shaping_Nm']<rows['static']['peak_before_shaping_Nm']


def test_paired_archive_and_hashes(study):
    from lift_contact_windows import verify
    from contact_transfer.full_recording import load_interval
    from contact_transfer.transfer_lift import check_lift_pmi
    d=study.STUDY.parent
    saved=study.read_json(d/'summary.json')
    assert saved['protocol']==study.read_json(study.STUDY)
    limits,cases=study.force_cases(saved['bounds'],saved['protocol']['pulses'])
    assert limits==saved['common_force_limits_N']
    verify(study.read_json(d/'windows.json'),saved['ablation'])
    for stage,options in [('control',study.control_cases()),('ablation',cases)]:
        rows=saved[stage]
        study.verify_pairs(stage,rows,options)
        for mode,methods in rows.items():
            for m,table in methods.items():
                if stage=='ablation':
                    folder=d/'plans'/mode/f'rb5-{m}'
                    record=study.read_json(folder/'planning.json')
                    assert record['planned'] and record['backend']==m
                    assert record['config']==study.config(mode)
                    assert record['source']['source_robustness_enabled']==(mode=='on')
                    assert record['objective']==sum(r['objective'] for r in record['intervals'])
                    assert [r['index'] for r in record['intervals']]==[0,1,2]
                    for k,row in enumerate(record['intervals']):
                        r=load_interval(folder/f'interval{k}.npz',row['initial_sha256'])
                        check_lift_pmi(record,row,r,k==0)
                        assert row['passed'] and row['independent']['passed']
                        assert row['objective']==r.objective and row['primal']==r.primal_residual
                for label,outcome in table.items():
                    file=d/stage/mode/m/label/'result.json'
                    r=study.read_json(file)
                    assert study.digest(file)==outcome['result_sha256']
                    assert r['execution_passed']==outcome['execution_passed']
                    assert r['plan_id']==outcome['plan_id']
                    assert r['compiled_model_sha256']==outcome['model']
                    assert r['initial_pose_sha256']==outcome['initial_pose']
                    assert r['guard']==saved['protocol']['control']['guard']
                    assert r['admittance_time_constant_s']==saved['protocol']['control']['admittance_time_constant_s']
                    expected=[p.to_dict() for p in options[label].get('disturbances',[])]
                    assert r.get('external_disturbances',[])==study.json.loads(study.json.dumps(expected))
                    assert r.get('initial_translation_offsets_world_m',{})==options[label].get('initial_translation_offsets',{})
                    count=sum(r['joint_check']['saturated_samples'])
                    assert count==outcome['saturated_samples']
                    assert r['joint_check']['passed']==(count==0)
                    assert outcome['continuous_passed']==(outcome['execution_passed'] and
                                                         not any(outcome['missed_by_contact']))


def test_servo_handles_reference_limit_even_below_knee(servo):
    guard=ServoReserve(servo,knee_fraction=.9,limit_fraction=.98)
    q=np.array([0.,2.,0.,0.])
    v=np.zeros_like(q)
    ref=q.copy()
    ref[1]+=.05
    assert guard.apply(q,v,ref)[1]==2.
    # Zero requested effort before clipping. Clipping would cause saturation.
    v[1]=2.
    ref[1]=2.4
    with pytest.raises(RuntimeError,match='incompatible'):
        guard.apply(q,v,ref)


def test_contact_windows_check_unforced_prefix(study):
    from lift_contact_windows import verify
    base=study.STUDY.parent
    w=study.read_json(base/'windows.json')
    w['on']['ipopt']['nominal']['prefix_sha256']='different'
    with pytest.raises(ValueError,match='pre-pulse'):
        verify(w,study.read_json(base/'summary.json')['ablation'])


def test_preload_followup_requires_same_trajectories_and_disturbances(study):
    from lift_contact_windows import verify
    d=study.STUDY.parent
    original=study.read_json(d/'summary.json')
    extra=study.read_json(d/'floor10/summary.json')
    study.verify_followup(original,extra,10.)
    verify(study.read_json(d/'floor10/windows.json'),extra['ablation'])
    assert original['protocol']['control']['guard']['normal_reference_min_N']==8.
    for mode,methods in extra['ablation'].items():
        for method,trials in methods.items():
            for label,trial in trials.items():
                key=Path('ablation')/mode/method/label/'result.json'
                baseline=study.read_json(d/key)
                file=d/'floor10'/key
                current=study.read_json(file)
                assert trial['result_sha256']==study.digest(file)
                study.same(baseline,current,('initial_pose_sha256','plan_id','compiled_model_sha256',
                           'admittance_time_constant_s','native_point_mu','actuator_modes',
                           'engine_version','timestep','attachments','case_id'))
                assert baseline.get('external_disturbances')==current.get('external_disturbances')
                assert current['guard']==extra['protocol']['control']['guard']
                assert trial['execution_passed']==current['execution_passed']
                assert trial['saturated_samples']==sum(current['joint_check']['saturated_samples'])
                assert trial['continuous_passed']==(trial['execution_passed'] and
                                                       not any(trial['missed_by_contact']))
    modified=deepcopy(extra)
    modified['protocol']['pulses']['duration_s']=.1
    with pytest.raises(ValueError,match='controller follow-up'):
        study.verify_followup(original,modified,10.)
    modified=deepcopy(extra)
    for row in modified['ablation']['on']['ipopt'].values():
        row['plan_id']='modified'
    with pytest.raises(ValueError,match='plan_id'):
        study.verify_followup(original,modified,10.)


@pytest.mark.parametrize('folder_name', ['.', 'floor10'])
def test_per_run_export_keeps_original_scoring_and_nominal_baselines(study,tmp_path,folder_name):
    import csv
    from lift_contact_windows import export_csv
    folder=study.STUDY.parent/folder_name
    table=tmp_path/'view.csv'
    export_csv(table,study.read_json(folder/'summary.json'),study.read_json(folder/'windows.json'))
    assert table.read_bytes()==(folder/'outcomes.csv').read_bytes()
    with table.open() as f:
        rows=list(csv.DictReader(f))
    assert len(rows)==28
    assert sum(float(r['peak_force_N'])==0. for r in rows)==4
    for r in rows:
        passed=r['execution_passed']=='True'
        assert (r['moment_1Nm_passed']=='True')==(passed and float(r['peak_moment_Nm'])<=1.)
        missed=sum(int(v) for k,v in r.items() if k.startswith('missed_'))
        assert (r['continuous_passed']=='True')==(passed and missed==0)


def test_signed_gap_separates_unloaded_overlap_from_separation(study):
    from lift_support_gap import sphere_box_gap,summarize
    c=np.array([[0.,0.,1.],[1.,1.,1.],[1.03,1.04,0.],[0.,0.,0.],[1.1,0.,0.]])
    d=sphere_box_gap(c,np.ones(3),.05)
    np.testing.assert_allclose(d,[-.05,-.05,0.,-1.05,.05],atol=1.e-15)
    gap=-np.ones(4000)
    loaded=np.ones(4000,dtype=bool)
    gap[2000:2003]=[-.0001,0.,.0001]
    loaded[2000:2003]=False
    spans=summarize(gap,loaded,4000,4500)
    assert spans['pulse']==dict(missing=3,separated=1,unloaded_touch=2,
                                max_signed_gap_m=.0001,peak_tick=4002)
    assert spans['pre']['missing']==spans['post']['missing']==0


@pytest.mark.parametrize('folder_name', ['.', 'floor10'])
def test_signed_gap_archive_links_the_same_traces_and_contact_counts(study,folder_name):
    root=study.STUDY.parent/folder_name
    measurements=study.read_json(root/'gaps.json')
    counts=study.read_json(root/'windows.json')
    for mode,methods in counts.items():
        for method,rows in methods.items():
            for label,r in rows.items():
                gap=measurements[mode][method][label]
                assert gap['trace_sha256']==r['trace_sha256']
                assert 0<=gap['max_distance_error_m']<1.e-9
                for key in ('pre','pulse','post'):
                    g=gap['windows'][key]
                    assert g['missing']==r['windows'][key]['missed'][3]
                    assert g['separated']+g['unloaded_touch']==g['missing']
                    assert (g['max_signed_gap_m']>0.)==(g['separated']>0)
