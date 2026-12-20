"""The contact formulation and solver choice are independent of robot model."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from contact_transfer.contacts import Capability
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.implicit_ddp import ImplicitDDP
from contact_transfer.optimization import SolverSettings
from contact_transfer.trajectory import Contact, interval_structure


def test_backend_is_per_interval_and_not_an_initializer():
    settings=replace(scenario_solver_settings(), interval_backend='ci-ddp',
                     interval_policy='transcribe',interval_seed='smooth')
    first, a=settings.for_interval()
    second, b=settings.for_interval()
    assert first.backend==second.backend==settings.for_target().backend=='ipopt'
    assert isinstance(a,ImplicitDDP) and a is not b and a.batch_readout
    assert settings.interval_seed=='smooth'
    with pytest.raises(ValueError,match='instance'):
        settings.for_interval(ImplicitDDP())
    with pytest.raises(ValueError,match='interval_backend'):
        replace(settings,interval_backend='not-a-solver')
    with pytest.raises(ValueError,match='interval_policy'):
        replace(settings,interval_policy='stationary')


def test_switching_nlp_plugins_drops_incompatible_options():
    settings=replace(scenario_solver_settings(),interval_backend='sqp-osqp')
    profile, direct=settings.for_interval()
    assert direct is None and profile.backend=='sqp-osqp'
    assert not any(k.startswith('ipopt.') for k in profile.options)
    assert settings.backend=='ipopt' and 'ipopt.mu_strategy' in settings.options


def test_same_arms_with_optional_environment_is_still_cito():
    hold=tuple(range(4))
    point=Contact('point',[0,0,0],[0,0,-1],robot_index=0,frame='tip',
                  maintained_steps=hold,sticking_steps=hold)
    grip=Contact('grip',[0,0,0],[0,0,1],Capability.force_gripper([10]*3),
                 robot_index=1,frame='grasp',attached_steps=hold)
    env=Contact('jig',[0,0,0],[0,0,1],nodes=(3,))
    assert interval_structure([point,grip],4)['formulation']=='fixed_mode_to'
    assert interval_structure([point,grip,env],4)==dict(
        formulation='restricted_cito',unresolved_cells={'jig':[3]})
    assert interval_structure([replace(point,sticking_steps=())],4)['formulation']=='restricted_cito'
    released=replace(point,sticking_steps=(),maintained_steps=(),released_steps=hold)
    assert interval_structure([released],4)['unresolved_cells']=={}


def test_transcribe_bypasses_condensed_dwell_and_release(monkeypatch):
    from contact_transfer import full_trajectory, full_static
    settings=replace(SolverSettings(),interval_backend='ci-ddp',interval_policy='transcribe')
    p=SimpleNamespace(task_definition=SimpleNamespace(keyframes=[dict(time=0.),dict(time=1.)]),
                      system=SimpleNamespace(object_q=slice(1,8)))
    left=SimpleNamespace(phase='released',q=np.zeros(8))
    monkeypatch.setattr(full_trajectory,'interval_contacts',lambda *a: ())
    def entered(*a,**kw):
        raise RuntimeError('full graph')
    def condensed(*a,**kw):
        raise AssertionError('inappropriate reduction')
    monkeypatch.setattr(full_static,'stationary_interval',condensed)
    monkeypatch.setattr(full_static,'released_arm_interval',condensed)
    monkeypatch.setattr(full_trajectory,'initial_interval',entered)
    for value in (0.,.1):
        with pytest.raises(RuntimeError,match='full graph'):
            full_trajectory.solve_interval(p,0,left,SimpleNamespace(q=np.r_[value,np.zeros(7)]),settings)
