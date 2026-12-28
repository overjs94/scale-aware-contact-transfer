"""Object rate and acceleration consistent with the executed Lie-Hermite pose."""

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation


def _rates(delta, first, last, h, s):
    v = (6 * s * (1 - s) / h) * delta + (3 * s * s - 4 * s + 1) * first + (3 * s * s - 2 * s) * last
    a = ((6 - 12 * s) / h**2) * delta + ((6 * s - 4) * first + (6 * s - 2) * last) / h
    return v, a


def pose_rates(q0, q1, v0, v1, h, s):
    """Return body twist and its time derivative, followed by any joint rates."""
    from .full_trajectory import hermite

    if not (h > 0 and np.isfinite(h) and 0 <= s <= 1):
        raise ValueError("Invalid Hermite clock")
    r0, r1 = (Rotation.from_quat(q[3:7]) for q in (q0, q1))
    relative = r0.inv() * r1
    phi = relative.as_rotvec()
    end = pin.Jlog3(relative.as_matrix()) @ v1[:3]
    z = hermite(np.zeros(3), phi, v0[:3], end, h, s)
    dz, ddz = _rates(phi, v0[:3], end, h, s)
    J = pin.Jexp3(z)
    omega = J @ dz
    rel = Rotation.from_rotvec(z)
    # Directional derivative of the SO(3) right Jacobian applied to dz.
    # Its analytic limit is zero at z=0, including stationary keyframes.
    u = z @ z
    if u < 1.0e-4:
        b = 1 / 6 - u / 120 + u * u / 5040
        da = -1 / 12 + u / 180 - u * u / 6720
        db = -1 / 60 + u / 1260 - u * u / 60480
    else:
        r = np.sqrt(u)
        a = (1 - np.cos(r)) / u
        b = (1 - np.sin(r) / r) / u
        da = (np.sin(r) / r - 2 * a) / u
        db = (a - 3 * b) / u
    cross = np.cross(z, dz)
    alpha = J @ ddz + (z @ dz) * (-da * cross + db * np.cross(z, cross)) + b * np.cross(dz, cross)
    dp, ddp = _rates(q1[:3] - q0[:3], r0.apply(v0[3:6]), r1.apply(v1[3:6]), h, s)
    inv = (r0 * rel).inv()
    vel = inv.apply(dp)
    acc = inv.apply(ddp) - np.cross(omega, vel)
    dq, ddq = _rates(q1[7:] - q0[7:], v0[6:], v1[6:], h, s)
    return np.r_[omega, vel, dq], np.r_[alpha, acc, ddq]


def object_rates(obj, q0, q1, v0, v1, h, s):
    if not hasattr(obj, "q_slices"):
        return pose_rates(q0, q1, v0, v1, h, s)
    v, a = np.empty_like(v0, dtype=float), np.empty_like(v0, dtype=float)
    for name, qs in obj.q_slices.items():
        vs = obj.v_slices[name]
        v[vs], a[vs] = pose_rates(q0[qs], q1[qs], v0[vs], v1[vs], h, s)
    return v, a


def scheduled_support(trajectory, k, groups):
    """An external load path is present in the optimized contact schedule."""
    return any(
        name not in groups and np.linalg.norm(values[k][-3:]) > 0.1 * trajectory.dt[k]
        for name, values in trajectory.impulses.items()
    )


def loaded_interfaces(active, capabilities, planned):
    """Respect zero normal targets. Emit native booleans for execution logs."""
    return tuple(
        bool(held and (cap.kind != "P" or w[5] > 1.0e-6))
        for held, cap, w in zip(active, capabilities, planned, strict=True)
    )


def measured_support(obj, environment, length):
    """Return balance penalty weights only for free roots with measured external support."""
    if (
        not np.isfinite(length)
        or length <= 0
        or np.shape(environment) != (obj.nv,)
        or not np.isfinite(environment).all()
    ):
        raise ValueError("Expected finite generalized support and positive characteristic length")
    weights = np.zeros(obj.nv)
    roots = obj.v_slices.values() if hasattr(obj, "v_slices") else [slice(0, obj.nv)]
    for vs in roots:
        if np.linalg.norm(environment[vs][3:6]) > 0.1:
            weights[vs.start : vs.start + 3] = 1 / length**2
            weights[vs.start + 3 : vs.start + 6] = 1.0
    return weights if np.any(weights) else None
