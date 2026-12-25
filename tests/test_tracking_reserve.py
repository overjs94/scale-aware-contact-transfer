"""Planning reserves may shrink the feasible set but never relax execution gates."""
from types import SimpleNamespace
import numpy as np
import pytest

from contact_transfer.trajectory import Contact, interval_structure, solve_cito, TrajectoryResult
from contact_transfer.resting_trajectory import dwell_blocks
from contact_transfer.contacts import Capability
from contact_transfer.transfer_lift import lift_contacts
from contact_transfer.system import MechanicalSystem, RigidObject


@pytest.mark.parametrize('value', [-1, np.nan, np.inf, 20])
def test_preload_domain(value):
    with pytest.raises(ValueError,match='reserve'):
        Contact('point',np.zeros(3),[0,0,1],Capability(normal_max=20),
                maintained_steps=(0,),maintained_normal_min_N=value)


def test_dwell_partition_and_release_preserve_force_semantics():
    c=Contact('pad',np.zeros(3),[0,0,1],maintained_steps=(0,1),sticking_steps=(0,1),maintained_normal_min_N=2.)
    starts, counts=dwell_blocks([c],4)
    assert tuple(starts)==(0,2) and tuple(counts)==(2,2)
    assert interval_structure([c],4)['unresolved_cells']['pad']==[2,3]


def test_maintained_floor_is_in_newtons():
    # Vertical equilibrium at rest determines the 9.81 N normal force.
    obj=RigidObject(1.,np.zeros(3),np.eye(3)*.02)
    system=MechanicalSystem([],obj)
    q=np.r_[0.,0.,.5,0.,0.,0.,1.]
    seed=TrajectoryResult(np.tile(q,(9,1)),np.zeros((9,6)),np.zeros((8,0)),
        np.full(8,.05),{'floor':np.tile([0.,0.,9.81*.05],(8,1))},0.,0.,0.,0.,0.,False,())
    def solve(minimum):
        c=Contact('floor',np.zeros(3),[0,0,1],Capability(normal_max=20),
                  plane_offset=.5,maintained_steps=tuple(range(8)),maintained_normal_min_N=minimum)
        return solve_cito(system,q,q,[c],steps=8,duration=.4,initial=seed,
                          friction_speed_model='huber_norm',friction_relaxations=(1e-8,)*3,
                          eliminate_endpoint_redundancy=True)
    r=solve(2.)
    np.testing.assert_allclose(r.impulses['floor'][:,2]/r.dt,9.81,atol=2e-5)
    with pytest.raises(RuntimeError):
        solve(11.)


def test_lift_reserves_do_not_change_physical_limits_or_departing_contact():
    cfg=dict(gripper_moment_bounds=[1.]*3,gripper_force_bounds=[10.]*3,
             point_mu=.6,point_normal_max=20.)
    p=SimpleNamespace(case=SimpleNamespace(data=dict(optimization=cfg)),
                      config={'tracking_reserve':dict(point_min_N=2.,gripper_moment_Nm=.1)},
                      points=np.zeros((3,3)),normals=np.tile([0.,0.,-1.],(3,1)))
    grip,held,leaving=lift_contacts(p,2,6)
    np.testing.assert_allclose(grip.capability.bounds,[.9]*3+[10.]*3)
    assert held.maintained_normal_min_N==2 and held.maintained_steps==tuple(range(6))
    assert not leaving.maintained_steps
    assert cfg['gripper_moment_bounds']==[1.]*3 and cfg['point_normal_max']==20.
    p.config['tracking_reserve']['gripper_moment_Nm']=1.
    with pytest.raises(ValueError,match='moment reserve'):
        lift_contacts(p,2,6)
    p.config['tracking_reserve'] = dict(point_min_N=20.)
    with pytest.raises(ValueError, match='Point force reserve'):
        lift_contacts(p,2,6)


def test_mixed_lift_qdldl_recovery_preserves_contact_gates(tmp_path):
    pytest.importorskip('qdldl')
    import json
    from pathlib import Path
    from contact_transfer.transfer_lift import setup, optimize_lift
    from contact_transfer.full_recording import load_interval
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root/'configs/transfer-lift-reserve.json').read_text())
    config['shared_tool'] = True
    result = optimize_lift(setup(tmp_path,'rb5',config),'pdip-qdldl',tmp_path)
    assert result['planned']
    row = result['intervals'][2]
    assert row['independent']['passed'] and row['primal'] < 1e-6
    final = load_interval(tmp_path/'interval2.npz',row['initial_sha256'])
    assert final.continuation['interval_backend']=='pdip-qdldl'
    assert final.continuation['kkt_recovery_steps'] >= 0
