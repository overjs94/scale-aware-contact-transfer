"""Reconstruct the optimized drive independently of CasADi and the controller."""
import json
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.mobile_panel import MobileCase, MobilePlan, SKID_MU
from contact_transfer.mobile_carry import Drive, ground_model, validate_drive


@pytest.fixture
def carry(tmp_path):
    data = Path(__file__).resolve().parents[1]/'docs/validation/realization/mobile'
    case = MobileCase.load(shared_tool_directory=tmp_path)
    meta = json.loads((data/'planning.json').read_text())
    with np.load(data/'drive.npz') as d, np.load(data/'plan.npz') as p:
        drive = Drive(*(d[key] for key in ('time','x','speed','acceleration','ground')),
                      meta['whole_body'])
        return MobilePlan(case,*(p[key] for key in ('time','q','v','a','reactions','torque')),
                          meta['residual'],meta['source'],meta['workspace'],drive)


def test_whole_body_plan_identity_includes_actuation(carry):
    plan_id = carry.plan_id()
    carry.torque[50,0] += .01
    assert carry.plan_id() != plan_id
    plan_id = carry.plan_id()
    for t, speed in zip(carry.drive.times,carry.drive.speed):
        assert carry.drive_reference(t)[1][0] == pytest.approx(speed)
    carry.drive.speed[10] += .001
    assert carry.plan_id() != plan_id


def test_ground_virtual_work_and_independent_balance(carry):
    if not Path('.cache/rby1/base_collision_9.obj').exists():
        pytest.skip('Fetch RBY1 collision meshes to reconstruct support geometry')
    wheels,radius,G,_ = ground_model(carry.case,Path('.cache/rby1'))
    velocity = np.zeros(carry.case.floating.nv)
    velocity[3] = .1
    velocity[6+np.array(wheels)] = -.1/radius
    np.testing.assert_allclose(velocity @ G, [0.]*6+[-.1*SKID_MU]*2,atol=1e-10)
    report = validate_drive(carry)
    assert report['independent_passed']
    assert report['minimum_ground_normal_N'] > 0
    assert report['minimum_effort_margin_Nm'] > 0
    carry.torque[50,wheels[0]] += .01
    with pytest.raises(RuntimeError,match='joint_balance'):
        validate_drive(carry)
    carry.drive.ground[0,0] = np.nan
    with pytest.raises(ValueError,match='Nonfinite'):
        validate_drive(carry)


def test_nodal_admittance_and_two_releases():
    from types import SimpleNamespace
    from contact_transfer.transfer_lift import CarryAdmittance
    c = object.__new__(CarryAdmittance)
    c.centres = np.array([0.,1.,2.,3.])
    c.plan = SimpleNamespace(reactions=np.broadcast_to(np.arange(1.,5.)[:,None,None],(4,3,6)))
    c.release,c.mobile_release = 1.5,2.5
    c.time_constant_s = .4
    c.offset = np.full((2,3),.001)
    np.testing.assert_allclose(c.reaction_reference(1.),2.)
    np.testing.assert_allclose(c.reaction_reference(1.5)[0],2.5)
    np.testing.assert_allclose(c.reaction_reference(1.5)[2],0.)
    np.testing.assert_allclose(c.reaction_reference(2.5),0.)
    for t in (1.5,2.5):
        c.observe(None,SimpleNamespace(opt=SimpleNamespace(timestep=.001)),SimpleNamespace(ncon=0),t)
        np.testing.assert_allclose(c.offset[1],0.)
        assert bool(np.linalg.norm(c.offset[0])) == (t < c.mobile_release)
