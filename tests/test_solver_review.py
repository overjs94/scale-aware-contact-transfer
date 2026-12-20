"""Regression checks for solver routing, seed boundaries and physical grasps."""
import casadi as ca
import numpy as np
import pytest

from contact_transfer.optimization import (
    SQP_QP, SolverSettings, backend_available, equality, solve,
)
from contact_transfer.path_seed import progress_seed
from contact_transfer.full_scene import check_passive_objects


@pytest.mark.parametrize('method',['smooth','minimum_acceleration','ddp','fddp','csqp'])
@pytest.mark.parametrize('n,duration',[(2,.05),(7,4.2),(16,5.)])
def test_timing_seeds_have_exact_endpoints_and_midpoint_dynamics(method,n,duration):
    if method in ('ddp','fddp'):
        pytest.importorskip('crocoddyl')
    if method == 'csqp':
        pytest.importorskip('mim_solvers')
    x,v = progress_seed(n,duration,method)
    assert np.all(np.diff(x) >= 0)
    np.testing.assert_array_equal(x[[0,-1]], [0.,1.])
    np.testing.assert_array_equal(v[[0,-1]], [0.,0.])
    np.testing.assert_allclose(np.diff(x),duration/n*.5*(v[:-1]+v[1:]),atol=1e-12)


def test_minimum_acceleration_has_no_more_effort_than_smooth():
    _,v0 = progress_seed(16,4.,'smooth')
    _,v1 = progress_seed(16,4.,'minimum_acceleration')
    assert np.linalg.norm(np.diff(v1)) < np.linalg.norm(np.diff(v0))
    with pytest.raises(ValueError):
        progress_seed(1,1.,'smooth')
    with pytest.raises(ValueError):
        progress_seed(4,np.nan,'smooth')
    with pytest.raises(ValueError):
        progress_seed(4,1.,'unknown')


def test_batched_equality_retains_order_and_rejects_constant_and_nonfinite_rows():
    opt = ca.Opti()
    x = opt.variable(2,2)
    f = ca.Function('rows',[x],[ca.vertcat(x[3],x[0]-x[0],x[1],ca.floor(x[2]))])
    equality(opt,f(x))
    assert opt.ng == 3
    np.testing.assert_array_equal(opt.value(opt.g,[x==ca.DM([[1.,3.5],[2.,4.]])]),[4.,2.,3.])
    equality(opt,ca.MX.zeros(3,1))
    for value in (np.nan,np.inf,1.):
        with pytest.raises(ValueError,match='inconsistent constant'):
            equality(opt,ca.vertcat(x[0],ca.MX(value)))
    assert opt.ng == 3


@pytest.mark.parametrize('name', [*SQP_QP, "sleqp"])
def test_sqp_real_plugin_and_original_constraint_residual(name):
    if not backend_available(name):
        pytest.skip('Optional QP plugin unavailable')
    opt = ca.Opti()
    x = opt.variable(2)
    opt.minimize(ca.sumsqr(x-1))
    equality(opt,ca.vertcat(x[0]+x[1]-1,0))
    sol,residual = solve(opt,SolverSettings(backend=name))
    assert residual < 2e-6
    np.testing.assert_allclose(sol.value(x),.5,atol=1e-6)
    with pytest.raises(ValueError,match='QP plugin'):
        solve(opt,SolverSettings(backend=name,options={'qpsol':'mismatch'}))


def test_full_scene_rejects_even_inactive_object_weld_and_actuator():
    mj = pytest.importorskip('mujoco')
    def model(extra):
        return mj.MjModel.from_xml_string(
            '<mujoco><worldbody><body name="object"><freejoint name="root"/>'
            '<geom size=".05"/></body></worldbody>'+extra+'</mujoco>')
    assert check_passive_objects(model(''),['object'],[])['free_object_roots']==1
    with pytest.raises(ValueError,match='equality'):
        check_passive_objects(model('<equality><weld body1="object" active="false"/></equality>'),
                              ['object'],[])
    with pytest.raises(ValueError,match='actuator'):
        check_passive_objects(model('<actuator><motor joint="root"/></actuator>'),['object'],[])
