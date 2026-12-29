"""Signorini–Coulomb contact with impulse ordering (t1, t2, n).

Lee et al., T-RO 2025, eqs. (5), (16)–(17). The nested projection is
a local check of the contact law, independent of the trajectory solver.
"""
import numpy as np


def strict_projection(trial, mu):
    """Clamp the normal first, then project into its Coulomb disk."""
    p = np.asarray(trial, dtype=float).reshape(3).copy()
    if not np.isfinite(p).all() or not np.isfinite(mu) or mu < 0:
        raise ValueError('Invalid point impulse or friction coefficient')
    p[2] = max(0., p[2])
    radius = mu*p[2]
    norm = np.linalg.norm(p[:2])
    if norm > radius:
        p[:2] *= radius/norm
    return p


def check_point(impulse, tangent, normal, mu, *, beta=1.):
    """Unsmoothed point residuals. beta converts relative speed to impulse.

    normal includes the gap bias. The fixed points are independent of
    positive beta. Keep feasibility and work checks in their own units.
    """
    if not np.isfinite(beta) or beta <= 0:
        raise ValueError('Positive finite projection scale required')
    p = np.asarray(impulse, dtype=float).reshape(3)
    t = np.asarray(tangent, dtype=float).reshape(2)
    projected = strict_projection(p-beta*np.r_[t,normal], mu)
    return dict(scc_closing_m_s=max(0.,-float(normal)),
                scc_cone_Ns=max(0.,float(np.linalg.norm(p[:2])-mu*p[2]),-float(p[2])),
                scc_normal_J=abs(float(p[2]*normal)),
                scc_friction_J=abs(float(p[:2]@t+mu*p[2]*np.linalg.norm(t))),
                scc_projection_Ns=float(np.linalg.norm(p-projected,np.inf)))
