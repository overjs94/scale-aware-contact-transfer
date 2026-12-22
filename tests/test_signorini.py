"""Representative-velocity contacts and independent checks of archived plans."""
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer import Robot
from contact_transfer.contacts import Capability
from contact_transfer.full_validation import validate_interval
from contact_transfer.optimization import SolverSettings
from contact_transfer.signorini import check_point, strict_projection
from contact_transfer.system import MechanicalSystem
from contact_transfer.trajectory import Contact, TrajectoryResult, solve_cito


def test_strict_projection_does_not_inflate_normal():
    # Euclidean cone projection would generate a positive normal here.
    np.testing.assert_array_equal(strict_projection([5,0,-1],.5),[0,0,0])
    np.testing.assert_allclose(strict_projection([3,4,2],.5),[.6,.8,2.])
    np.testing.assert_allclose(strict_projection([.1,-.2,2],.5),[.1,-.2,2])
    with pytest.raises(ValueError):
        strict_projection([np.nan,0,1],.5)


@pytest.mark.parametrize('beta',[.1,1.,100.])
def test_nested_projection_fixed_points_and_violations(beta):
    def err(p,ut,un):
        return check_point(p,ut,un,.5,beta=beta)
    assert max(err([0,0,0],[1,-1],.1).values()) == 0.
    assert max(err([.1,.2,2],[0,0],0.).values()) == 0.
    assert max(err([-.6,-.8,2],[3,4],0.).values()) < 1.e-12
    assert err([.6,.8,2],[3,4],0.)['scc_friction_J'] == pytest.approx(10.)
    assert err([.1,.2,2],[0,0],.1)['scc_normal_J'] == pytest.approx(.2)
    assert err([0,0,0],[0,0],-.1)['scc_closing_m_s'] == pytest.approx(.1)
    # Small friction work by itself can miss slow slip.
    assert err([0,0,.001],[.001,0],0.)['scc_projection_Ns'] > 2.e-5


def free_body(tmp_path):
    path = tmp_path/'object.urdf'
    path.write_text("""<robot name="object"><link name="body"><inertial>
      <mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/>
    </inertial></link></robot>""")
    return Robot(path,floating_base=True)


@pytest.mark.parametrize('update',['contact_pmi_scc','contact_pmi_scc_centered'])
def test_unknown_contact_and_open_candidate(tmp_path, update):
    obj=free_body(tmp_path)
    sys=MechanicalSystem([],obj.symbolic())
    q=obj.neutral()
    n,h=6,.05
    cap=Capability(mu=.5,normal_max=30.)
    cs=[Contact(name,np.zeros(3),[0.,0.,1.],cap,plane_offset=level,object_frame='body')
        for name,level in [('floor',0.),('lower',-.1)]]
    seed=TrajectoryResult(np.tile(q,(n+1,1)),np.zeros((n+1,6)),np.zeros((n,0)),
        np.full(n,h),dict(floor=np.tile([0.,0.,9.81*h],(n,1)),lower=np.zeros((n,3))),
        0.,0.,0.,0.,0.,False,())
    result=solve_cito(sys,q,q,cs,steps=n,duration=n*h,configuration_update=update,
        eliminate_endpoint_redundancy=True,initial=seed,friction_speed_model='huber_norm',
        relaxations=(1.e-8,),friction_relaxations=(1.e-8,),settings=SolverSettings(max_iterations=100,options={'expand':False,'ipopt.mu_strategy':'adaptive','ipopt.mu_init':1e-6,'ipopt.bound_push':1e-8,'ipopt.bound_frac':1e-8}))
    assert result.continuation['structure']['formulation']=='restricted_cito'
    assert max(result.continuation['midpoint_scc'].values())<2.e-5
    np.testing.assert_allclose(result.impulses['floor'][:,2],9.81*h,atol=2.e-5)
    np.testing.assert_allclose(result.impulses['lower'],0.,atol=2.e-5)
    problem=SimpleNamespace(system=sys,task_definition=SimpleNamespace(id='panel',object=obj),robots=[])
    assert validate_interval(problem,result,cs)['passed']
    # A terminal velocity of zero cannot hide slip in the final cell, even
    # if stored solver diagnostics claim that the projection check passed.
    result.v[-2,3]=.02
    report=validate_interval(problem,result,cs)
    assert not report['passed']
    assert report['residuals']['scc_projection_Ns']==pytest.approx(.01,abs=1.e-6)



@pytest.mark.parametrize('task',['panel','box','assembly'])
def test_opt_in_profile(task):
    from contact_transfer.configuration import load_task_configuration
    cfg=load_task_configuration(task,'configs/pmi-scc.json')
    assert cfg.transition.configuration_update=='contact_pmi_scc'
    assert cfg.formulation_mode=='declared_extension'


@pytest.mark.parametrize('update',['contact_pmi_scc','contact_pmi_scc_centered'])
def test_sliding_last_cell_with_stationary_endpoints(tmp_path, slider_urdf, update):
    # A prismatic arm moves a mass over a rough horizontal plane. At the
    # final node v=0, but over the last cell friction still does work.
    obj=free_body(tmp_path)
    arm=Robot(slider_urdf)
    sys=MechanicalSystem([arm.symbolic()],obj.symbolic())
    n,h=8,.05
    cap=Capability(mu=.3,normal_max=30.)
    floor=Contact('floor',np.zeros(3),[0.,0.,1.],cap,object_frame='body',
                  maintained_steps=tuple(range(n)),maintained_normal_min_N=3.)
    grip=Contact('grip',np.zeros(3),[0.,0.,1.],Capability.force_gripper([50.]*3),
                 robot_index=0,frame='link2',object_frame='body',attached_steps=tuple(range(n)))
    speed=.1*np.sin(np.pi*np.arange(n+1)/n)
    x=np.r_[0.,np.cumsum(h*(speed[1:]+speed[:-1])/2)]
    q=np.tile(np.r_[np.zeros(3),obj.neutral()],(n+1,1))
    q[:,[0,3]]=x[:,None]
    v=np.zeros((n+1,9))
    v[:,[0,6]]=speed[:,None]
    normal=9.81*h
    floor_p=np.tile([-cap.mu*normal,0.,normal],(n,1))
    grip_p=np.zeros((n,6))
    grip_p[:,3]=floor_p[:,0]-np.diff(speed)
    tau=np.zeros((n,3))
    tau[:,0]=(3*np.diff(speed)-grip_p[:,3])/h
    tau[:,2]=9.81
    seed=TrajectoryResult(q,v,tau,np.full(n,h),
        dict(floor=floor_p@floor.basis(),grip=np.c_[grip_p[:,:3],grip_p[:,3:]@grip.basis()]),
        0.,0.,0.,0.,0.,False,())
    result=solve_cito(sys,q[0],q[-1],[grip,floor],steps=n,duration=n*h,
        configuration_update=update,eliminate_endpoint_redundancy=True,
        initial=seed,friction_speed_model='huber_norm',objective_mode='feasibility',
        relaxations=(1.e-8,),friction_relaxations=(1.e-8,),
        settings=SolverSettings(max_iterations=100,options={'expand':False,
            'ipopt.mu_strategy':'monotone','ipopt.mu_init':1.e-8}))
    assert result.grasp_velocity_model=='pmi_midpoint'
    v_last=.5*result.v[-2:,6:].sum(axis=0)
    assert v_last[0]>.001
    last=floor.basis()@result.impulses['floor'][-1]
    assert last[0]==pytest.approx(-cap.mu*last[2],abs=2.e-5)
    assert last@v_last<0.


def test_contact_motion_includes_rolling(monkeypatch):
    from pathlib import Path
    from scipy.spatial.transform import Rotation
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from audit_pmi_slip import advect, tangential

    # A sphere translates by R*dtheta as it rolls over the origin. The
    # instantaneous difference of material velocities vanishes there.
    theta=1.e-4
    origin=np.zeros((1,3))
    normal=np.array([[0.,0.,1.]])
    center=np.array([[0.,0.,1.],[theta,0.,1.]])
    R=Rotation.from_rotvec([[0.,0.,0.],[0.,theta,0.]]).as_matrix()
    k=np.array([0])
    rolled=advect(origin,center,R,k)
    slid=advect(origin,center,np.tile(np.eye(3),(2,1,1)),k)
    np.testing.assert_allclose(tangential(rolled,normal),0.,atol=2.e-12)
    np.testing.assert_allclose(tangential(slid,normal),[[theta,0.,0.]])


def test_published_contact_replays_match_inputs_and_scope():
    import json
    from hashlib import sha256
    from pathlib import Path

    data=Path('docs/validation/pmi-scc/data')
    baseline=json.loads((data/'before/result.json').read_text())
    plans=set()
    for stage in ['before','after','optimized']:
        run=json.loads((data/stage/'result.json').read_text())
        native=run['native']
        plans.add(native['plan_id'])
        for key in ('compiled_model_sha256','initial_pose_sha256','case_id','timestep',
                    'controller_configuration','contacts_enabled','engine_version'):
            assert native[key]==baseline['native'][key]
        assert run['passive_objects']==baseline['passive_objects']
        assert run['passive_objects']['attachments']==[]
        assert not run['passive_objects']['object_pose_prescribed']
        assert run['scope']['archived_indices']==[0,3,4,5,6,7]
        assert not run['scope']['full_reoptimization']
        slip=json.loads((data/stage/'slip.json').read_text())
        assert slip['plan_id']==native['plan_id']
        assert slip['window_s']==[4.,13.]
        assert len(slip['tools'])==2
        folder=data/'optimized' if stage=='optimized' else data
        key='before' if stage=='before' else 'after'
        for i in (1,2):
            result=json.loads((folder/f'comparison{i}.json').read_text())
            info=run['scope']['replacements'][str(i)]
            assert result[key]['independent']['passed']
            assert result[key]['passes_scc']==(stage!='before')
            assert info['mode']==result[key]['method']
            expected=(result['seed_sha256'] if stage=='before' else
                      sha256((folder/f'interval{i}.npz').read_bytes()).hexdigest())
            assert info['sha256']==expected
    assert len(plans)==3


def test_screw_averaged_plane_port_preserves_gap_and_work(tmp_path):
    import casadi as ca
    from contact_transfer.discretization import averaged_plane_map, rigid_plane_port
    from contact_transfer.full_validation import numeric_contact

    obj = free_body(tmp_path)
    sys = MechanicalSystem([],obj.symbolic())
    problem = SimpleNamespace(system=sys,task_definition=SimpleNamespace(object=obj),robots=[])
    c = Contact('plane',[.12,-.04,.08],np.array([.36,.48,.8]),
                Capability(mu=.6,normal_max=30.),object_frame='body')
    assert rigid_plane_port(sys,c)
    q = obj.integrate(obj.neutral(),np.array([.2,-.4,.1,-.1,.2,.35]))
    v = ca.MX.sym('v',6)
    h = .21
    center = sys.integrate(ca.DM(q),h*v/2)
    J = averaged_plane_map(sys,c,center,v,h,c.geometry(sys,center)[1])
    port = ca.Function('port',[v],[J,ca.jacobian(J@v,v)])
    for scale in (0.,1.e-6,.1,2.):
        speed = np.r_[scale*np.array([1.,-1.5,.9]),.25,-.1,.3]
        qn = obj.integrate(q,h*speed)
        Jbar,D = map(np.array,port(speed))
        assert np.isfinite(D).all()
        gap = numeric_contact(problem,c,qn)[0]-numeric_contact(problem,c,q)[0]
        assert h*(Jbar@speed)[2] == pytest.approx(gap,abs=1.e-12)
        nodes,weights = np.polynomial.legendre.leggauss(16)
        p = np.array([.1,-.12,2.])
        reference = sum(weight*numeric_contact(problem,c,obj.integrate(q,h*speed*(1+t)/2))[1].T@p/2
                        for t,weight in zip(nodes,weights))
        np.testing.assert_allclose(Jbar.T@p,reference,atol=2.e-12,rtol=0.)
