"""Reduced rolling PMI inverse dynamics along a validated longitudinal carry."""

from dataclasses import dataclass, replace
from pathlib import Path
from time import process_time

import numpy as np
from scipy import sparse
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import block_diag

from .conic_backends import solve_conic
from .mobile_carry import (
    _frames,
    _robot_map,
    drive_bounds,
    ground_model,
    validate_drive,
)


@dataclass
class RollingLoads:
    times: np.ndarray
    loads: np.ndarray
    torque: np.ndarray
    ground: np.ndarray
    checks: dict

    def arrays(self):
        return dict(time=self.times, loads=self.loads, torque=self.torque, ground=self.ground)

    def sample(self, t):
        i = int(np.clip(np.searchsorted(self.times, t), 1, len(self.times) - 1))
        a = np.clip((t - self.times[i - 1]) / (self.times[i] - self.times[i - 1]), 0.0, 1.0)
        return tuple((1 - a) * arr[i - 1] + a * arr[i] for arr in (self.loads, self.torque))


def root(M):
    values, U = np.linalg.eigh(M)
    if not np.all(np.isfinite(values)) or min(values) <= 0:
        raise ValueError("Positive rolling inertia required")
    return (U * np.sqrt(values)) @ U.T


def split(x0, x2, z0, z2, S0, S2, h, inertia):
    """Two equal PMI cells with unchanged knot configurations and velocities."""
    x1 = 0.5 * (x0 + x2)
    for _ in range(12):
        S1 = inertia(x1)
        x1 = np.linalg.solve(S0 + 2 * S1 + S2, (S0 + S1) @ x0 + (S1 + S2) @ x2 + h * (z0 - z2))
        S1 = inertia(x1)
        z1 = (S0 + S1) @ (x1 - x0) / h - z0
        if np.max(abs(z1 + z2 - (S1 + S2) @ (x2 - x1) / h)) < 1.0e-10:
            return x1, z1, S1
    raise ValueError("Rolling root iteration failed")


def inverse(robot, L, q0, q1, qm, w, z0, z1, S0, S1, h):
    """Power-dual effort lift. Only the rolling subspace has a work identity."""
    v = L @ w
    M = robot.mass(qm)
    g = L.T @ robot.gravity(qm)
    z = 0.5 * (z0 + z1)
    S = 0.5 * (S0 + S1)
    K = L.T @ robot.coriolis(qm, v) @ L - S @ (S1 - S0) / h
    U = robot.energy(q1, v * 0) - robot.energy(q0, v * 0)
    defect = U - h * g @ w
    if z @ z < 1.0e-24 and abs(defect) > 1.0e-10:
        raise ValueError("Nonzero potential defect at rest")
    correction = z * defect / (z @ z) if z @ z >= 1.0e-24 else 0.0
    reduced = S @ (z1 - z0 + correction) / h + g + 0.5 * (K - K.T) @ w
    bias = robot.bias(qm, v)
    acc = L @ np.linalg.solve(L.T @ M @ L, reduced - L.T @ bias)
    y = robot.inverse_dynamics(qm, v, acc)
    energy = robot.energy(q1, L @ np.linalg.solve(S1, z1)) - robot.energy(q0, L @ np.linalg.solve(S0, z0))
    return y, abs(energy - h * v @ y), max(abs(L.T @ y - reduced))


def allocate(plan, t, q, y, G, seed, bounds, *, external=None):
    """Allocate physical world loads at two tools, two wheels and rear supports."""
    robot = plan.case.floating
    cfg = plan.case.data["optimization"]
    caps, minimum, grip = bounds
    mu = plan.drive.audit["settings"]["wheel_mu"]
    frames, axes, centre, demand = _frames(plan, t)
    maps = []
    balance = []
    closure = 0.0
    for j, name in enumerate(("tip_right", "tip_left")):
        T = robot.fk(q, name)
        closure = max(closure, np.max(abs(T - frames[j])))
        B = block_diag(axes[j], axes[j])[:, 3 * j :]
        maps.append(robot.jacobian(q, name, "world_aligned").T @ B)
        arm = T[:3, 3] - centre
        balance.append(np.vstack((B[:3] + np.cross(arm, B[3:].T).T, B[3:])))
    # Variable order is a local wrench, a local point force and 8 ground forces.
    H = np.hstack([*maps, G])
    E = np.vstack([np.hstack([*balance, np.zeros((6, 8))]), H[:6]])
    # Robot reacts to the panel. An external wrench on the panel reduces
    # what the robots supply. Coordinates are world axes at the panel origin.
    if external is not None:
        if np.shape(external) != (6,) or not np.isfinite(external).all():
            raise ValueError("Expected a finite angular-first world wrench")
        demand = demand - external
    b = np.r_[-demand, y[:6]]
    I = np.eye(17)
    A = np.vstack([I[:6], -I[:6], I[8], -I[8], -I[15:], H[6:], -H[6:]])
    d = np.r_[grip, grip, cfg["point_normal_max"], -minimum, 0.0, 0.0, caps + y[6:], caps - y[6:]]
    cones = np.vstack(
        [
            np.vstack([friction * I[i + 2], I[i : i + 2]])
            for i, friction in ((6, cfg["point_mu"]), (9, mu), (12, mu))
        ]
    )
    # Nearest feasible cell reactions to the original nodal command.
    weights = np.r_[
        1.0 / np.square(grip),
        np.full(3, 1.0 / cfg["point_normal_max"] ** 2),
        np.full(8, 1.0 / np.linalg.norm(seed[2]) ** 2),
    ]
    ref = np.r_[axes[0].T @ seed[0][:3], axes[0].T @ seed[0][3:], axes[1].T @ seed[1][3:], seed[2]]
    x, status, _ = solve_conic(
        sparse.diags(weights, format="csc"),
        -weights * ref,
        sparse.csc_matrix(np.vstack((E, A, -cones))),
        np.r_[b, d, np.zeros(9)],
        equality_rows=len(E),
        linear_rows=len(A),
        soc_dimensions=[3] * 3,
    )
    if status != "Solved" or x is None:
        raise ValueError(f"Rolling reaction failure {status}")
    cone = (cones @ x).reshape(-1, 3)
    err = max(max(abs(E @ x - b)), max(A @ x - d), max(np.linalg.norm(cone[:, 1:], axis=1) - cone[:, 0]))
    if not np.isfinite(x).all() or err > 1.0e-7:
        raise ValueError(f"Rolling reaction failure {status} {err}")
    loads = np.stack((block_diag(axes[0], axes[0]) @ x[:6], np.r_[np.zeros(3), axes[1] @ x[6:9]]))
    return loads, y[6:] - H[6:] @ x, x[9:], err, closure


def rolling_loads(plan, *, refinements=2, mesh_dir=Path(".cache/rby1"), verify_vertices=()):
    """Optional vertex witnesses test feasibility without modifying nominal reactions."""
    vertices = np.asarray(verify_vertices, dtype=float)
    if vertices.size and (vertices.ndim != 2 or vertices.shape[1]!=6 or not np.isfinite(vertices).all()):
        raise ValueError("Expected a finite matrix of world wrenches")
    peak = 0.
    begin = process_time()
    validate_drive(plan, mesh_dir=mesh_dir)
    case = plan.case
    d = case.data
    robot = case.floating
    drive = plan.drive
    wheels, radius, G, _ = ground_model(case, mesh_dir)
    moving, B = _robot_map(case, wheels, radius)
    L = np.vstack([np.zeros((6, B.shape[1])), B])
    L[3, 0] = 1.0
    limits = case.rby.effort.copy()
    limits[wheels] = np.minimum(limits[wheels], d["control"]["wheel_effort"])
    bounds = drive_bounds(d["optimization"], drive.audit["settings"], limits)
    ix = np.searchsorted(plan.times, drive.times)
    ref = plan.q[ix[0], : case.rby.n].copy()
    ref[wheels] = 0.0
    X = np.c_[drive.x, plan.q[ix][:, moving] - ref[moving]]
    V = np.c_[drive.speed, plan.v[ix][:, moving]]
    if (
        np.max(abs(ref + X @ B.T - plan.q[ix, : case.rby.n])) > 1.0e-7
        or np.max(abs(V @ B.T - plan.v[ix, : case.rby.n])) > 1.0e-7
    ):
        raise ValueError("Non-rolling motion outside reduction")

    def pose(x):
        return np.r_[x[0], 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, ref + B @ x]

    def inertia(x):
        return root(L.T @ robot.mass(pose(x)) @ L)

    if type(refinements) is not int or not 1 <= refinements <= 16:
        raise ValueError("Expected 1 to 16 refinements")
    curve = CubicHermiteSpline(drive.times, X, V)
    times = np.linspace(drive.times[0], drive.times[-1], (len(ix) - 1) * refinements + 1)
    if not np.allclose(times[::refinements], drive.times, rtol=0.0, atol=1.0e-10):
        raise ValueError("Expected the uniform drive grid")
    if refinements > 1:
        X, V = curve(times), curve(times, 1)
    S = np.array([inertia(x) for x in X])
    Z = np.einsum("kij,kj->ki", S, V)
    rows = []
    errors = []
    for k, h in enumerate(np.diff(times) / 2):
        mid = split(X[k], X[k + 1], Z[k], Z[k + 1], S[k], S[k + 1], h, inertia)
        nodes = [(X[k], Z[k], S[k]), mid, (X[k + 1], Z[k + 1], S[k + 1])]
        for j, alpha in enumerate((0.25, 0.75)):
            x, z, s = nodes[j]
            xn, zn, sn = nodes[j + 1]
            w = np.linalg.solve(s + sn, z + zn)
            qm = pose(0.5 * (x + xn))
            y, work, dual = inverse(robot, L, pose(x), pose(xn), qm, w, z, zn, s, sn, h)
            t = times[k] + 2 * alpha * h
            i = k // refinements
            alpha = (t - drive.times[i]) / (drive.times[i + 1] - drive.times[i])
            grip, point = (1 - alpha) * plan.reactions[ix[i], :2] + alpha * plan.reactions[ix[i + 1], :2]
            ground = (1 - alpha) * drive.ground[i] + alpha * drive.ground[i + 1]
            loads, tau, reactions, err, closure = allocate(plan, t, qm, y, G, (grip, point, ground), bounds)
            for vertex in vertices:
                _, _, _, residual, _ = allocate(
                    plan, t, qm, y, G, (grip, point, ground), bounds, external=vertex
                )
                peak = max(peak,residual)
            rows.append((t, loads, tau, reactions))
            errors.append([max(abs(xn - x - h * w)), work, dual, err, closure])
    peaks = np.max(errors, axis=0)
    if not np.isfinite(peaks).all() or np.any(peaks > [1.0e-9, 1.0e-8, 1.0e-8, 1.0e-7, 2.0e-5]):
        raise ValueError(f"Rolling PMI verification failed {peaks}")
    checks = dict(
        zip(("kinematics", "work_J", "projected_effort", "allocation", "tool_frame"), peaks.tolist())
    )
    checks.update(
        cpu_s=process_time() - begin, cells=len(rows), refinements=refinements, seed_id=plan.plan_id()
    )
    if len(vertices):
        checks.update(vertices_world=vertices.tolist(), vertex_checks=len(rows)*len(vertices),
                      max_vertex_residual=peak)
    return RollingLoads(*(np.stack(x) for x in zip(*rows)), checks)


def with_rolling_pmi(plan):
    if plan.drive is None or plan.rolling is not None:
        raise ValueError("Expected a conventional coupled carry")
    return replace(plan, rolling=rolling_loads(plan))
