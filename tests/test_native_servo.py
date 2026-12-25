"""The optional native build is enabled by CT_TEST_EIGEN=1."""
import os
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.embodiments import load
from contact_transfer.hybrid_control import HybridSelection, HybridTorqueImpedance


def test_mode_is_explicit():
    arm=load('franka_panda')
    for options in [dict(mass_root=True),dict(backend='eigen'),dict(backend='other',midpoint=True)]:
        with pytest.raises(ValueError):
            HybridTorqueImpedance(arm,'panda_link8',**options)


@pytest.mark.skipif(os.getenv('CT_TEST_EIGEN')!='1',reason='Opt-in C++ compiler test')
@pytest.mark.parametrize('root',[False,True])
def test_native_predictor_pinocchio_parity_and_saturation(root):
    robot=load('franka_panda')
    rng=np.random.default_rng(114)
    def servo(backend):
        return HybridTorqueImpedance(robot,'panda_link8',backend=backend,
                                     mass_root=root,midpoint=True)
    a,b=servo('python'),servo('eigen')
    hits=set()
    for k in range(70):
        q,v,ad=rng.normal(size=(3,robot.nv))
        goals=q+(.001 if k%5 else 1.)*rng.normal(size=robot.nv)
        args=q,v,goals,v*.98,ad
        kwargs=dict(reaction_desired=rng.normal(size=6),reaction_measured=rng.normal(size=6),
                    contact_rotation_world=Rotation.random(random_state=rng).as_matrix(),dt=.001)
        a.selection=b.selection=HybridSelection.normal() if k%3 else HybridSelection(np.zeros(6))
        np.testing.assert_allclose(a.command(*args,**kwargs),b.command(*args,**kwargs),atol=1.e-7,rtol=0.)
        np.testing.assert_allclose(a.last['midpoint_velocity'],b.last['midpoint_velocity'],atol=1.e-8)
        np.testing.assert_allclose(a.integral,b.integral,atol=1.e-11)
        assert a.last['saturated']==b.last['saturated']
        hits.add(b.last['saturated'])
    assert hits=={True,False}
    assert b.diagnostics()['observed_steps']==69
    assert b.diagnostics()['max_impulse_residual']<=1.e-11
    b.reset()
    assert b.diagnostics()['steps']==0
    with pytest.raises(ValueError):
        b.command(*args,**dict(kwargs,contact_rotation_world=np.diag([1,1,-1])))
