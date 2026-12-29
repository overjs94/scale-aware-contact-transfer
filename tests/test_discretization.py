"""Native work, Jacobian and scheme checks without the trajectory optimizer."""
from types import SimpleNamespace

import casadi as ca
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.discretization import midpoint_kernel, resting_update, scheme
from contact_transfer.full_scenario import FullTask
from contact_transfer.full_validation import _native_blocks, validate_interval
from contact_transfer.system import MechanicalSystem
from contact_transfer.trajectory import TrajectoryResult


@pytest.mark.parametrize('task_id',['panel','box','assembly'])
def test_midpoint_inertia_and_passive_ports(tmp_path,task_id):
    task=FullTask.load(task_id,tmp_path/task_id)
    arm=task.arms[0]
    arm.base_pose[:3,:3]=Rotation.from_rotvec([.3,.2,-.1]).as_matrix()
    arm.base_pose[:3,3]=[.15,.2,-.35]
    obj=task.object
    sys=MechanicalSystem([arm.symbolic()],obj.symbolic(),object_passive_bias=lambda q,v:.2*v,
                         external_load=lambda q,v:.3*v)
    p=SimpleNamespace(system=sys,task_definition=task,robots=[arm])
    rng=np.random.default_rng(105)
    h=.12
    v,vn=rng.normal(0.,.25,(2,sys.nv))
    vm=(v+vn)/2
    q=np.r_[arm.neutral(),task.keyframes[0]['object_q']]
    qn=np.r_[arm.integrate(q[sys.q_slices[0]],h*vm[sys.v_slices[0]]),
             obj.integrate(q[sys.object_q],h*vm[sys.object_v])]
    # One dependent joint is reconstructed from closure, so its true
    # arithmetic midpoint differs from explicit half-step integration.
    qn[0]+=.0007
    args=q,qn,v,vn,h
    ports=h*.3*vm
    ports[sys.object_v]-=h*.2*vm[sys.object_v]
    plain=midpoint_kernel(sys,[],scheme('implicit_midpoint'))
    corrected=midpoint_kernel(sys,[],scheme('contact_pmi'))
    raw=np.asarray(plain(*args)).ravel()+ports
    pmi=np.asarray(corrected(*args)).ravel()+ports
    for r,qs,vs in _native_blocks(p):
        qm=(q[qs]+qn[qs])/2 if r is arm else r.integrate(q[qs],.5*h*vm[vs])
        expected=r.mass(qm)@(vn[vs]-v[vs])+h*r.bias(qm,vm[vs])
        np.testing.assert_allclose(raw[vs],expected,atol=1e-10)
        delta=r.energy(qn[qs],vn[vs])-r.energy(q[qs],v[vs])
        assert vm[vs]@pmi[vs]==pytest.approx(delta,abs=2e-11)
    # Undefined work direction at rest and on a velocity reversal.
    for a in (v,np.zeros_like(v)):
        np.testing.assert_allclose(corrected(q,q,a,-a,h),plain(q,q,a,-a,h),atol=2e-12)
    x=ca.MX.sym('x',sys.nv)
    jac=ca.Function('impulse_gradient',[x],[ca.jacobian(corrected(q,q,x,x,h),x)])
    assert np.isfinite(jac(np.zeros(sys.nv))).all()


def test_work_check_catches_false_stationary_motion(tmp_path):
    task=FullTask.load('panel',tmp_path/'panel')
    obj=task.object
    arm=task.arms[0]
    sys=MechanicalSystem([arm.symbolic()],obj.symbolic())
    p=SimpleNamespace(system=sys,task_definition=task,robots=[arm])
    q=np.r_[arm.neutral(),obj.neutral()]
    r=TrajectoryResult(np.stack((q,q)),np.zeros((2,sys.nv)),np.zeros((1,sys.nu)),
                       np.ones(1)*.1,{},0.,0.,0.,0.,0.,False,())
    r.configuration_update='contact_pmi'
    r.q[1,sys.object_q.start+2]+=.001
    report=validate_interval(p,r,[],audit_work=True)
    assert not report['passed']
    change=obj.energy(r.q[1,sys.object_q],r.v[1,sys.object_v])-obj.energy(q[sys.object_q],r.v[0,sys.object_v])
    assert report['residuals']['work_balance_J']==pytest.approx(change)
    assert report['work']['max_body_correction_J']==0.


def test_updates_do_not_silently_switch_retreat_integration():
    assert resting_update('contact_pmi')=='contact_pmi'
    assert resting_update('contact_coordinate_post_step')=='independent_se3'
    assert resting_update('contact_implicit_midpoint')=='implicit_midpoint'
    assert resting_update('contact_coordinate_midpoint')=='independent_midpoint'
    with pytest.raises(ValueError):
        scheme('midpoint_typo')


@pytest.mark.parametrize('task_id', ['panel','box','assembly'])
def test_joint_secant_uses_actual_displacement_and_independent_tree_work(tmp_path,task_id):
    task = FullTask.load(task_id,tmp_path/task_id)
    arm, obj = task.arms[0], task.object
    sys = MechanicalSystem([arm.symbolic()],obj.symbolic())
    p = SimpleNamespace(system=sys,task_definition=task,robots=[arm])
    h = .08
    v, vn = np.random.default_rng(124).normal(0.,.1,(2,sys.nv))
    w = .5*(v+vn)
    q = np.r_[arm.neutral(),task.keyframes[0]['object_q']]
    qn = np.r_[arm.integrate(q[sys.q_slices[0]],h*w[sys.v_slices[0]]),
               obj.integrate(q[sys.object_q],h*w[sys.object_v])]
    qn[0] += .0007
    w[sys.v_slices[0]] = (qn[sys.q_slices[0]]-q[sys.q_slices[0]])/h
    kernel = midpoint_kernel(sys,[],scheme('contact_pmi_secant'))
    I = np.asarray(kernel(q,qn,v,vn,h)).ravel()
    for b, qs, vs in _native_blocks(p):
        delta = b.energy(qn[qs],vn[vs])-b.energy(q[qs],v[vs])
        assert w[vs]@I[vs] == pytest.approx(delta,abs=2e-11)
    assert abs((w[0]-.5*(v[0]+vn[0]))*I[0]) > 1e-9
    assert resting_update('contact_pmi_secant')=='contact_pmi_secant'
    assert np.isfinite(kernel(q,q,v,-v,h)).all()


@pytest.mark.parametrize('task_id,update',[
    ('panel','contact_pmi_root'),('panel','contact_pmi_root_sylvester'),
    ('panel','contact_pmi_scc_centered'),('box','contact_pmi_scc_centered'),
    ('assembly','contact_pmi_scc_centered')])
def test_mass_root_stage_returns_transformed_velocity_and_object_work(tmp_path,task_id,update):
    from contact_transfer.full_validation import native_root_arm
    task=FullTask.load(task_id,tmp_path/task_id)
    arm,obj=task.arms[0],task.object
    sys=MechanicalSystem([arm.symbolic()],obj.symbolic())
    p=SimpleNamespace(system=sys,task_definition=task,robots=[arm])
    h=.04
    rng=np.random.default_rng(422)
    v,vn=rng.normal(0.,.12,(2,sys.nv))
    vm=(v+vn)/2
    q=np.r_[arm.neutral(),task.keyframes[0]['object_q']]
    qs,vs=sys.q_slices[0],sys.v_slices[0]
    qn=np.r_[arm.integrate(q[qs],h*vm[vs]),obj.integrate(q[sys.object_q],h*vm[sys.object_v])]
    kernel=midpoint_kernel(sys,[],scheme(update))
    impulse,w=(np.asarray(x).ravel() for x in kernel(q,qn,v,vn,h))
    if scheme(update).centered:
        from contact_transfer.discretization import force_state
        pose = np.asarray(force_state(sys,*map(ca.DM,(q,qn,v,vn,h)),scheme(update))[0]).ravel()
        np.testing.assert_allclose(pose[qs],(q[qs]+qn[qs])/2)
        np.testing.assert_allclose(pose[sys.object_q],
                                   obj.integrate(q[sys.object_q],.5*h*vm[sys.object_v]))
    _,speed=native_root_arm(arm,q[qs],qn[qs],v[vs],vn[vs],h,centered=scheme(update).centered)
    assert np.linalg.norm(speed-vm[vs])>1.e-7
    np.testing.assert_allclose(w[vs],speed,atol=1.e-10,rtol=0)
    np.testing.assert_allclose(w[sys.object_v],vm[sys.object_v])
    for body,qs,vs in _native_blocks(p):
        delta=body.energy(qn[qs],vn[vs])-body.energy(q[qs],v[vs])
        assert w[vs]@impulse[vs]==pytest.approx(delta,abs=2e-11)
    assert resting_update(update)==update


def test_centered_arm_time_reversal_and_position_consistency(tmp_path):
    from contact_transfer.discretization import root_arm_kernel
    from contact_transfer.full_validation import native_root_arm

    arm = FullTask.load('panel',tmp_path/'panel').arms[0]
    model = arm.symbolic()
    center = root_arm_kernel(model,centered=True)
    left = root_arm_kernel(model,direct_sylvester=True)
    q0,v0,a = np.random.default_rng(882).normal(0.,.4,(3,arm.nv))
    errors = []
    for h in [.16,.08,.04,.02]:
        q = q0-h*v0/2+h*h*a/8
        qn = q0+h*v0/2+h*h*a/8
        v,vn = v0-h*a/2,v0+h*a/2
        I,w = (np.array(x).ravel() for x in center(q,qn,v,vn,h))
        rev,wr = (np.array(x).ravel() for x in center(qn,q,-vn,-v,h))
        np.testing.assert_allclose(rev,I,atol=1.e-11,rtol=0.)
        np.testing.assert_allclose(wr,-w,atol=1.e-11,rtol=0.)
        raw,speed = native_root_arm(arm,q,qn,v,vn,h,centered=True)
        np.testing.assert_allclose(w,speed,atol=2.e-11,rtol=0.)
        # Check all impulse components, including the power-free part.
        def root(x):
            l,U = np.linalg.eigh(arm.mass(x))
            return (U*np.sqrt(l))@U.T
        B = (root(q)+root(qn))/2
        direction = B@(B@speed)
        change = arm.energy(qn,vn)-arm.energy(q,v)
        expected = raw + direction*((change-speed@raw)/(speed@direction))
        np.testing.assert_allclose(I,expected,atol=1.e-10,rtol=0.)
        wl = np.asarray(left(q,qn,v,vn,h)[1]).ravel()
        errors.append([np.linalg.norm(qn-q-h*x) for x in (wl,w)])
    # One-step position residual on a prescribed smooth path. This does
    # not assert a global convergence rate through contact transitions.
    orders = -np.diff(np.log2(errors),axis=0)
    np.testing.assert_allclose(orders[-1],[2.,3.],atol=.1)
    assert errors[-1][1]<errors[-1][0]/10.


def test_rigid_gravity_work_uses_the_full_quaternion_chart(tmp_path):
    """Check against energy subtraction off the manifold and native dynamics on it."""
    from contact_transfer.discretization import rigid_work_defect
    from contact_transfer.lie import integrate_floating

    task = FullTask.load('assembly', tmp_path/'assembly')
    rng = np.random.default_rng(5)
    h = .27
    for model in task.object.bodies.values():
        body = model.symbolic()
        for scale in (1., .99, 1.01):
            for magnitude in (0., 1.e-6, .01, 1.):
                q = np.r_[rng.normal(size=3), scale*Rotation.random(random_state=rng).as_quat()]
                v,vn = magnitude*rng.normal(size=(2,6))
                vm = (v+vn)/2
                qm = integrate_floating(q, .5*h*vm)
                qn = integrate_floating(q, h*vm)
                actual = float(rigid_work_defect(body, ca.DM(q), qm, ca.DM(vm), h))
                impulse = body.mass(qm)@(vn-v)+h*body.bias(qm,vm)
                expected = body.energy(qn,vn)-body.energy(q,v)-ca.dot(vm,impulse)
                assert abs(actual-float(expected)) < 1e-12
                if scale == 1.:
                    mid = model.integrate(q,.5*h*vm)
                    end = model.integrate(q,h*vm)
                    native = (model.energy(end,vn)-model.energy(q,v)
                              - vm@(model.mass(mid)@(vn-v)+h*model.bias(mid,vm)))
                    assert abs(actual-native) < 1e-12
    box = FullTask.load('box', tmp_path/'box').object.symbolic()
    with pytest.raises(ValueError,match='unarticulated'):
        rigid_work_defect(box,None,None,None,h)
