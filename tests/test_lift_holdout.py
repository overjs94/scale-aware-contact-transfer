"""Controller freeze, independent conic screen and matched-plant generalization."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.generalized_conic import SupportedPoint, encoding
from contact_transfer.mobile_carry import drive_bounds
from contact_transfer.multi_object import RigidCollection
from contact_transfer.system import planning_effort, reserved_effort


@pytest.fixture
def study(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_lift_holdout
    return benchmark_lift_holdout


@pytest.mark.parametrize('fraction', [True, -1.e-8, 1., 1.01, np.inf, np.nan, '0.1'])
def test_no_invalid_headroom(fraction):
    with pytest.raises(ValueError):
        reserved_effort(np.ones(2),fraction)


def test_planning_only_limits_preserve_physical_cost_scale():
    s = SimpleNamespace(effort=np.array([70.,10.,1.]))
    assert planning_effort(s) is s.effort
    s.effort_reserve_fraction=.1
    np.testing.assert_allclose(planning_effort(s),[63.,9.,.9])
    np.testing.assert_array_equal(s.effort,[70.,10.,1.])
    with pytest.raises(ValueError):
        reserved_effort([np.inf,1.],.1)


def test_drive_reserve_preserves_actual_limits_and_grip_forces():
    cfg=dict(point_normal_max=40.,gripper_moment_bounds=[1.,1.,1.],gripper_force_bounds=[20.]*3)
    reserve=dict(effort_fraction=.10,point_min_N=4.,gripper_moment_Nm=.1)
    efforts=np.array([10.,8.])
    cap,minimum,grip=drive_bounds(cfg,dict(tracking_reserve=reserve),efforts)
    np.testing.assert_allclose(cap,[9.,7.2])
    np.testing.assert_array_equal(efforts,[10.,8.])
    np.testing.assert_allclose(grip,[.9]*3+[20.]*3)
    assert minimum==4.
    for changed in (dict(point_min_N=40.),dict(point_min_N=True),dict(point_min_N=float('nan')),
                    dict(gripper_moment_Nm=1.),dict(gripper_moment_Nm=False),dict(missing=1)):
        with pytest.raises(ValueError):
            drive_bounds(cfg,dict(tracking_reserve=changed),efforts)


def test_conic_contact_floor_is_distinct_from_normal_maximum():
    c=SimpleNamespace(maintained_normal_min_N=4.,capability=SimpleNamespace(kind='P',mu=.8,normal_max=30.))
    _,L,b,cones=encoding(SupportedPoint(c))
    for v in (3.,4.,30.,31.):
        assert bool((L@np.array([0.,0.,v])<=b).all()) == (4<=v<=30)
    assert len(cones)==1
    np.testing.assert_allclose(cones[0][0]@np.array([3.,0.,5.]),[4.,3.,0.])


def test_compact_dwell_rejects_only_proven_infeasibility(study,tmp_path,monkeypatch):
    import contact_transfer.transfer_lift as lift
    import contact_transfer.resting_trajectory as rest
    cfg=study.read_json(study.ROOT/'plans/off/rb5-ipopt/planning.json')['config']
    p=lift.setup(tmp_path,'rb5',dict(cfg,precheck_dwell=True))
    keys=lift.lift_keys(p)
    monkeypatch.setattr(lift,'lift_keys',lambda problem:keys)
    def reject_nlp(*a,**kw):
        pytest.fail('A certified infeasible dwell should stop before the NLP')
    monkeypatch.setattr(rest,'resting_interval',reject_nlp)
    report=lift.optimize_lift(p,'ipopt',tmp_path,strict_pmi=True)
    assert not report['planned'] and report['stopped_at_infeasible_dwell']==0
    assert report['intervals'][0]['dwell_feasibility']['status']=='PrimalInfeasible'
    assert len(report['intervals'])==1 and not (tmp_path/'interval0.npz').exists()
    # Removing effort headroom alone restores static feasibility.
    p.system.effort_reserve_fraction=0.
    assert lift.dwell_feasibility(p,keys[0],lift.lift_contacts(p,0,4))['feasible']


def test_full_dwell_pulse_scales_each_free_body_and_rotates_to_world(study):
    from replay_sequence import dwell_pulses
    body=SimpleNamespace(tree=SimpleNamespace(root='root'),floating_base=True,n=0)
    obj=RigidCollection({'top':body,'leg':body})
    policy=SimpleNamespace(kind='body_weighted_wrench',body_weights=(.8,.2),
                           target_scales=[.1,.1,.1,1.,1.,1.],validation_fraction=.5)
    problem=SimpleNamespace(task_definition=SimpleNamespace(object=obj,
                  configuration=SimpleNamespace(disturbance=policy)),system=SimpleNamespace(object_q=slice(None)))
    q=np.r_[np.zeros(6),1.,np.zeros(5),2**-.5,2**-.5]
    first=SimpleNamespace(objective_mode='fixed_mode_dwell',q=np.stack([q,q]),v=np.zeros((2,12)),dt=np.array([2.]))
    episode=SimpleNamespace(problem=problem,preparation=.5,keyframes=[SimpleNamespace(q=q,rho=4.)],trajectories=[first])
    a,b=dwell_pulses(episode,[2.,0.,0.])
    assert a.body=='top_urdf_root' and b.body=='leg_urdf_root'
    assert a.start==1.25 and a.duration==.5
    np.testing.assert_allclose(a.force_world_N,[1.6,0.,0.])
    np.testing.assert_allclose(b.force_world_N,[0.,.4,0.],atol=1e-12)
    first.v[0,0]=.1
    with pytest.raises(ValueError,match='fixed initial'):
        dwell_pulses(episode,[1.,0.,0.])


def test_heldout_cases_are_in_every_certified_box(study):
    spec=study.read_json(study.ROOT/'protocol.json')
    assert spec['control']==study.read_json(study.STUDY.parent/'floor10/summary.json')['protocol']['control']
    assert len(list(study.jobs(Path('dry'),spec)))==48
    modified=deepcopy(spec)
    modified['pulses']['early']['direction']=[0,0,0]
    with pytest.raises(ValueError):
        study.scenarios(modified)
    for stage in ('trials','reserved'):
        selected,modes=study.matrix(stage,spec)
        for m in study.METHODS:
            for mode in modes:
                c=study.read_json(study.ROOT/stage/'certificates'/mode/f'{m}.json')
                if stage=='reserved':
                    assert c['planned_peak_ratio']<=.9+1.e-6
                    assert c['planned_min_normal_N']>=4.-1.e-6
                for plant in selected['plants']:
                    data=c['capacity'][plant]
                    assert len(data['cells'])==8
                    assert all(r['vertices']==64 and r['primal_residual']<2e-6 for r in data['cells'])
                    bounds=np.min([np.array(r['scale'][3:])*r['rho'] for r in data['cells']],axis=0)
                    np.testing.assert_array_equal(bounds,data['bound_N'])
                    for options in study.scenarios(spec).values():
                        for pulse in options.get('disturbances',()):
                            np.testing.assert_allclose(np.linalg.norm(pulse.force_world_N),spec['pulse_peak_N'])
                            assert np.all(abs(np.array(pulse.force_world_N))<bounds)
                            assert pulse.start>=2. and pulse.start+pulse.duration<=6.


def test_guarded_carry_keeps_nodal_loads_and_independent_releases():
    from contact_transfer.transfer_lift import GuardedCarryAdmittance
    c=object.__new__(GuardedCarryAdmittance)
    c.centres=np.arange(5,dtype=float)
    c.plan=SimpleNamespace(reactions=np.broadcast_to(np.arange(1.,6.)[:,None,None],(5,3,6)).copy())
    c.release,c.mobile_release,c.last_loaded=2.,4.,1
    saved=c.plan.reactions.copy()
    np.testing.assert_allclose(c.reaction_reference(.5),1.5)
    np.testing.assert_array_equal(c.reaction_reference(1.999),saved[1])
    for time in (2.,2.5,3.999):
        forces=c.reaction_reference(time)
        assert np.all(forces[2]==0.) and np.all(forces[:2]>0.)
    for time in (4.,5.):
        assert not c.reaction_reference(time).any()
    np.testing.assert_array_equal(c.plan.reactions,saved)


def test_static_cone_sweep_is_independent_of_solver_choice(study):
    out=study.ROOT/'preflight'
    rows=study.read_json(out/'static.json')
    for mode,values in rows.items():
        for normal in (2.,4.):
            table={d['fraction']:d['feasible'] for d in values if d['force_floor_N']==normal}
            assert set(table)=={0.,.02,.05,.10,.15}
            assert table=={f:f<=(.1 if mode=='on' else .02) for f in table}
        for method in study.METHODS:
            r=study.read_json(study.ROOT/f'plans/{mode}/rb5-{method}/planning.json')
            assert r['strict'] and r['tolerance']==1.e-6
            assert r['config']['tracking_reserve']==study.read_json(study.ROOT/'reserve.json')
            assert r['planned']==(mode=='on')
            assert [k['passed'] for k in r['intervals']]==[mode=='on',True,True]
            if mode=='off':
                screened=study.read_json(out/mode/method/'planning.json')
                assert screened['stopped_at_infeasible_dwell']==0 and not screened['planned']
                assert screened['intervals'][0]['dwell_feasibility']['status']=='PrimalInfeasible'
