"""Independent reference for Kim et al. 2017, Sec. 4.1 and contact ports."""
import casadi as ca
import numpy as np
import pytest

from contact_transfer.discretization import principal_root, root_arm_kernel
from contact_transfer.embodiments import load
from contact_transfer.full_validation import native_root_arm
from contact_transfer.mass_root import generalized_step, symmetric_transform


def test_repeated_eigenvalues_and_sylvester_derivatives():
    S = principal_root(3)
    A = ca.MX.sym('a',3,3)
    direction = np.array([[0.,.1,.3],[.1,2.,0.],[.3,0.,-.2]])
    d = ca.jtimes(S(A),A,ca.DM(direction))
    d2 = ca.jtimes(d,A,ca.DM(direction))
    fn = ca.Function('differentials',[A],[S(A),d,d2])
    for mass in [np.eye(3)*2.,np.diag([.002,.01,12.])]:
        r,ds,dds = (np.array(x) for x in fn(mass))
        np.testing.assert_allclose(r@r,mass,atol=5.e-13)
        np.testing.assert_allclose(ds@r+r@ds,direction,atol=1.e-10)
        np.testing.assert_allclose(dds@r+r@dds,-2*ds@ds,atol=1.e-7)
        ref,inv,rate=symmetric_transform(mass,direction/2)
        np.testing.assert_allclose(r,ref,atol=1.e-11)
        np.testing.assert_allclose(ds,rate,atol=1.e-9)
    with pytest.raises(ValueError):
        symmetric_transform(np.diag([0.,1.]),np.zeros((2,2)))


def test_generalized_kinematics_and_power_with_nonconstant_inertia():
    robot=load('franka_panda')
    rng=np.random.default_rng(8)
    n=robot.nv
    q=rng.normal(size=n)
    v=rng.normal(size=n)
    K=np.diag(np.linspace(4.,18.,n))
    h=.004
    S,_,_=symmetric_transform(robot.mass(q),robot.coriolis(q,v))
    xi=S@v
    for _ in range(15):
        M=robot.mass(q)
        C=robot.coriolis(q,v)
        S,T,dS=symmetric_transform(M,C)
        Q=T@C@T-dS@T
        np.testing.assert_allclose(S@S,M,atol=1.e-12)
        np.testing.assert_allclose(Q+Q.T,0.,atol=1.e-11)
        J=robot.jacobian(q,'panda_link8')
        wrench=rng.normal(size=6)
        force=J.T@wrench
        qn,xin=generalized_step(q,xi,M,C,K,force,h)
        mid=.5*(xi+xin)
        np.testing.assert_allclose((qn-q)/h,T@mid,atol=1.e-12)
        np.testing.assert_allclose((xin-xi)/h+Q@mid,T@(force-K@((qn+q)/2)),atol=1.e-11)
        work=h*wrench@(J@T@mid)
        assert h*mid@(T@force)==pytest.approx(work,abs=1.e-13)
        assert .5*(xin@xin-xi@xi+qn@K@qn-q@K@q)==pytest.approx(work,abs=1.e-11)
        q,xi=qn,xin
        _,T,_=symmetric_transform(robot.mass(q),np.zeros_like(M))
        v=T@xi
        assert v@robot.mass(q)@v==pytest.approx(xi@xi,abs=1.e-11)


@pytest.mark.parametrize("direct,centered", [(False,False),(True,False),(False,True)])
@pytest.mark.parametrize("embodiment", ["franka_panda", "rb5", "ur5e", "kuka_iiwa7",
                                          "kinova_gen3", "xarm7", "rb3"])
def test_root_arm_sx_mx_vs_pinocchio_and_sylvester(direct,centered,embodiment):
    robot=load(embodiment)
    f=root_arm_kernel(robot.symbolic(),direct_sylvester=direct,centered=centered)
    rng=np.random.default_rng(421)
    for _ in range(12):
        q,v,vn=rng.normal(size=(3,robot.nv))
        h=.03
        qn=q+h*.5*(v+vn)
        I,w=(np.array(z).ravel() for z in f(q,qn,v,vn,h))
        independent,speed=native_root_arm(robot,q,qn,v,vn,h,centered=centered)
        delta=robot.energy(qn,vn)-robot.energy(q,v)
        if centered:
            from scipy.linalg import sqrtm
            B=(sqrtm(robot.mass(q))+sqrtm(robot.mass(qn)))/2
            polar=B@(B@speed)
        else:
            polar=robot.mass(q)@speed
        independent+=polar*(delta-speed@independent)/(speed@polar)
        np.testing.assert_allclose(I,independent,atol=1.e-10)
        np.testing.assert_allclose(w,speed,atol=1.e-10)
        assert abs(I@w-delta)<1.e-10
    q=robot.neutral()
    z=np.zeros(robot.nv)
    I,w=f(q,q,z,z,h)
    np.testing.assert_allclose(np.array(I).ravel(),h*robot.gravity(q),atol=1.e-11)
    np.testing.assert_allclose(w,0.,atol=1.e-12)
