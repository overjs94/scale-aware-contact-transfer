"""Generalized-coordinate passive midpoint core, Kim et al., IJRR 2017 §4.1."""
import numpy as np


def symmetric_transform(mass, coriolis):
    """Principal SPD root, inverse root and material derivative via Sylvester."""
    M,C=np.asarray(mass,float),np.asarray(coriolis,float)
    if (M.ndim!=2 or M.shape[0]!=M.shape[1] or M.shape!=C.shape
            or not np.isfinite(C).all() or not np.allclose(M,M.T,rtol=1e-10,atol=1e-12)):
        raise ValueError('Expected symmetric inertia and conformable Coriolis matrix')
    lam,U=np.linalg.eigh(M)
    if not np.isfinite(lam).all() or np.min(lam)<=0:
        raise ValueError('Inertia must be positive definite')
    d=np.sqrt(lam)
    X=(U.T@(C+C.T)@U)/(d[:,None]+d[None,:])
    return (U*d)@U.T,(U/d)@U.T,U@X@U.T


def generalized_step(q,xi,M,C,K,force,h):
    """Eqs. 36–40, linear joint potential. xi is carried to the next step.

    force includes applied and contact loads in joint space, excluding -Kq.
    Evaluate M, C at q_k, v_k. To recover v_next use S(q_next)^-1 xi_next.
    """
    if h<=0 or not np.isfinite(h):
        raise ValueError('Positive timestep required')
    S,T,dS=symmetric_transform(M,C)
    Q=T@C@T-dS@T
    A=2*np.eye(len(q))/h+Q+.5*h*T@K@T
    mid=np.linalg.solve(A,2*xi/h+T@(force-K@q))
    return q+h*T@mid,2*mid-xi
