"""Independent checks of a fixed-torso planner and its free-base execution model."""
import json
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.transfer_lift import setup,lift_keys,lift_contacts
from contact_transfer.trajectory import interval_structure


@pytest.mark.parametrize('support',['rb5','panda'])
@pytest.mark.parametrize('shared',[False,True])
def test_locked_torso_arm_reduction_preserves_dynamics_and_contact_jacobians(tmp_path,support,shared):
    config=json.loads(Path('configs/transfer-lift.json').read_text())
    if shared:
        config['shared_tool']=True
    problem=setup(tmp_path,support,config)
    case=problem.case
    if shared:
        from contact_transfer.spherical_tool import specification
        for robot,frame,profile in [(case.rby,'tip_left','mobile_support_tool'),
                                    (case.panda,'tip','external_support_tool')]:
            info=case.data[profile]
            assert info['urdf_sha256']==specification()['urdf_sha256']
            neutral=robot.neutral()
            rel=np.linalg.inv(robot.fk(neutral,info['ee_frame']))@robot.fk(neutral,frame)
            np.testing.assert_allclose(rel,specification()['ee_to_tip'],atol=1e-12)
        assert 'ee_finger_l1' not in case.rby.tree.links
        assert 'ee_finger_r1' in case.rby.tree.links
    keys=lift_keys(problem)
    q=case.ready.copy()
    v=np.zeros_like(q)
    for i,idx in enumerate(problem.indices):
        q[idx]=keys[2][problem.system.q_slices[i]]
        v[idx]=np.linspace(.05,.15,len(idx))
    M=case.rby.mass(q)
    b=case.rby.bias(q,v)
    for i,(idx,frame) in enumerate(zip(problem.indices,('tip_right','tip_left'))):
        robot=problem.robots[i]
        sub=robot.symbolic()
        np.testing.assert_allclose(sub.mass(q[idx]),M[np.ix_(idx,idx)],atol=1e-9)
        np.testing.assert_allclose(np.ravel(sub.bias(q[idx],v[idx])),b[idx],atol=1e-9)
        J=robot.jacobian(q[idx],frame,'world_aligned')
        np.testing.assert_allclose(J,case.rby.jacobian(q,frame,'world_aligned')[:,idx],atol=1e-9)
    np.testing.assert_allclose(M[np.ix_(*problem.indices)],0.,atol=1e-10)
    assert case.panda.n==(6 if support=='rb5' else 7)
    structures=[interval_structure(lift_contacts(problem,k,n),n) for k,n in enumerate(config['steps'])]
    assert [s['formulation'] for s in structures]==['fixed_mode_to','fixed_mode_to','restricted_cito']
    assert structures[-1]['unresolved_cells']=={'under_left':list(range(config['steps'][-1]))}


def test_invalid_grid_rejected_before_building_scene(tmp_path):
    with pytest.raises(ValueError,match='grids'):
        setup(tmp_path,'rb5',dict(steps=[4,8]))


def test_measured_envelope_uses_tool_reaction_and_sums_contacts():
    from types import SimpleNamespace
    from contact_transfer.transfer_lift import measured_envelopes,GROUPS
    source=dict(source_group_ids=list(GROUPS),target_positions_m=np.zeros((3,3)),
                target_normals=np.tile([0.,0.,-1.],(3,1)))
    data=dict(fixed_release=6.,seat_time=28.,optimization=dict(point_normal_max=40.,
              gripper_force_bounds=[20,20,30],gripper_moment_bounds=[1]*3,point_mu=.8))
    tool,panel='panda_tool_collision_0','panel_collision_0'
    trace=SimpleNamespace(metadata={'timestep':1.},time=np.arange(4.),
        object_pose=np.tile([0.,0.,0.,0.,0.,0.,1.],(4,1,1)),contact_position=np.zeros((2,3)),
        contact_time=np.full(2,2.),contact_pair=np.array([[panel,tool],[tool,panel]]),
        contact_wrench=np.array([[0.,0.,0.,0.,0.,-6.],[0.,0.,0.,0.,0.,4.]]))
    check=measured_envelopes(data,source,trace)['under_left']
    assert check['passed'] and check['peak_normal_N']==10.
    trace.contact_wrench[0,3]=9.
    check=measured_envelopes(data,source,trace)['under_left']
    assert not check['passed'] and check['peak_force_violation_N']==pytest.approx(1.)


@pytest.mark.parametrize('seconds',[.2,.4,.8])
def test_admittance_filter_decay_and_release(seconds):
    from types import SimpleNamespace
    from contact_transfer.transfer_lift import LiftAdmittance
    loads=np.zeros((3,6))
    loads[1:,5]=-1.
    c=SimpleNamespace(offset=np.full((2,3),.001),release=6.,time_constant_s=seconds,mobility=LiftAdmittance.mobility,
                      reaction_reference=lambda t: loads)
    LiftAdmittance.observe(c,None,SimpleNamespace(opt=SimpleNamespace(timestep=.001)),
                           SimpleNamespace(ncon=0),6.)
    expected=np.full((2,3),.001)
    expected[0,2]+=.003*.001
    np.testing.assert_allclose(c.offset,expected/(1+.001/seconds))


def test_admittance_does_not_command_departed_point():
    from types import SimpleNamespace
    from contact_transfer.transfer_lift import LiftAdmittance
    loads=np.ones((4,3,6))
    loads[2:,2]=0.
    controller=SimpleNamespace(plan=SimpleNamespace(reactions=loads),centres=np.array([.5,1.5,2.]))
    np.testing.assert_array_equal(LiftAdmittance.reaction_reference(controller,2.)[2],0.)
    np.testing.assert_array_equal(LiftAdmittance.reaction_reference(controller,2.1)[2],0.)
