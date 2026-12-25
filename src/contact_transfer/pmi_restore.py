"""Fixed-base warm starts for changed endpoints on a centered PMI grid."""

from copy import deepcopy
from dataclasses import replace
from hashlib import sha256
from time import process_time

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve

from .discretization import ZERO_POWER


def balance_point_shift(seed, contacts, sites):
    """Re-center a sticking point's impulse on the same rigid link.

    With an unchanged point basis the transported linear impulse is unchanged.
    Divide the missing moment equally among attached Cartesian grasps (the
    minimum squared moment change). A cone check precedes witness replacement.
    """
    for point in contacts:
        if point.name not in sites or not point.sticking_steps or point.capability.kind != "P":
            continue
        old, basis = sites[point.name]
        delta = np.asarray(old) - point.point_object
        if np.linalg.norm(delta) <= 1e-9 or not np.allclose(basis, point.basis(), atol=1e-12, rtol=0.0):
            continue
        for k in point.sticking_steps:
            grasps = [
                c
                for c in contacts
                if c.robot_index is not None
                and c.object_frame == point.object_frame
                and k in c.attached_steps
                and c.capability.kind == "G"
                and c.capability.has_moment
                and c.force_coordinates in (None, "cartesian")
            ]
            for grip in grasps:
                force = basis @ seed.impulses[point.name][k]
                seed.impulses[grip.name][k, :3] += grip.basis().T @ np.cross(delta, force) / len(grasps)


def transport(problem, reference, seed, contacts):
    """Retain the reference clock, net load and object motion.

    The original endpoint shift is differentiated in physical time. Recompute
    inverse dynamics with the same work cap as the bounded PMI transcription.
    Only the arm blocks are used by the subsequent restoration step.
    """
    from .full_validation import _native_root_port, numeric_contact

    sys = problem.system
    if (
        any(arm.floating_base for arm in problem.robots)
        or sys.object_v.start != sys.nu
        or not np.array_equal(reference.dt, seed.dt)
        or np.any(seed.dt <= 0.0)
        or not np.isfinite(seed.dt).all()
        or not len(seed.dt)
    ):
        raise ValueError("Arm restoration requires a common positive clock and fixed bases")
    r = deepcopy(seed)
    balance_point_shift(r, contacts, getattr(seed, "reference_sites", {}))
    times = np.r_[0.0, np.cumsum(r.dt)]
    s = times / times[-1]
    shift = r.q[0] - reference.q[0]
    delta = (r.q[-1] - reference.q[-1]) - shift
    if max(abs(shift[sys.object_q]).max(), abs(delta[sys.object_q]).max()) > 1.0e-9:
        raise ValueError("Object endpoints must match for arm-only restoration")
    r.q = reference.q + shift + np.outer(s * s * (3 - 2 * s), delta)
    for i, (robot, qs, vs) in enumerate(zip(problem.robots, sys.q_slices, sys.v_slices, strict=True)):
        r.v[:, vs] += np.outer(6 * s * (1 - s) / times[-1], delta[qs])
        for k, h in enumerate(r.dt):
            q, qn = r.q[k : k + 2, qs]
            v, vn = r.v[k : k + 2, vs]
            impulse, w, d = _native_root_port(robot, q, qn, v, vn, h, True)
            denom = w @ d
            coefficient = (
                (robot.energy(qn, vn) - robot.energy(q, v) - w @ impulse) / denom
                if denom > ZERO_POWER
                else 0.0
            )
            impulse = impulse + np.clip(coefficient, -0.1, 0.1) * d
            mid = 0.5 * (r.q[k] + r.q[k + 1])
            mid[sys.object_q] = problem.task_definition.object.integrate(
                r.q[k, sys.object_q], h * 0.25 * (r.v[k, sys.object_v] + r.v[k + 1, sys.object_v])
            )
            for contact in contacts:
                if contact.robot_index == i:
                    impulse -= (
                        numeric_contact(problem, contact, mid)[1][:, vs].T @ r.impulses[contact.name][k]
                    )
            r.tau[k, vs] = impulse / h
    return r


def project(jac, p, x, lo, hi, cols, scales, steps, *, torque=None):
    """Damped least squares on movable columns. Rank candidates on ALL rows."""
    eq = lo == hi
    x = x.copy()
    best = x.copy()
    trace = []
    # If the first coupled step increases the residual, eliminate the fully
    # actuated momentum equations and back-substitute their torques instead.
    rows = eq.copy()
    eliminated = False
    for i in range(steps + 1):
        g, J = jac(x, p)
        g = np.asarray(g).ravel()
        if not np.isfinite(g).all():
            break
        matrix = J.sparse().tocsr()
        error = float(max(0.0, np.max(g - hi), np.max(lo - g)))
        if i == 1 and torque is not None and error > trace[0]:
            control = matrix[eq][:, torque].tocsc()
            if np.all(np.diff(control.indptr) == 1) and len(np.unique(control.indices)) == len(torque):
                eliminated = True
                momentum = np.flatnonzero(eq)[control.indices]
                rows[momentum] = False
                trace.append(error)
                x = best.copy()
                continue
        if eliminated:
            # One scalar torque per row. The clock is fixed during restoration,
            # so all torque contributions (also to box limits) are affine.
            coeff = np.asarray(matrix[momentum, torque]).ravel()
            if np.any(abs(coeff) < 1e-12):
                break
            du = (lo[momentum] - g[momentum]) / coeff
            x[torque] += du
            g += matrix[:, torque] @ du
            error = float(max(0.0, np.max(g - hi), np.max(lo - g)))

        if not trace or error < min(trace):
            best = x.copy()
        trace.append(error)
        if error < 1.0e-8 or i == steps:
            break
        A = matrix[rows][:, cols].multiply(scales).tocsr()
        norm = np.sqrt(np.array(A.multiply(A).sum(1)).ravel())
        keep = norm > 1.0e-9
        if not keep.any():
            break
        B = A[keep].multiply((1 / norm[keep])[:, None]).tocsr()
        diff = (lo[rows] - g[rows])[keep] / norm[keep]
        damp = max(1.0e-10, 1.0e-4 * 0.2**i)
        dx = scales * (B.T @ spsolve(B @ B.T + damp * sparse.eye(B.shape[0]), diff))
        size = max(abs(dx / scales))
        if not np.isfinite(dx).all() or size == 0:
            break
        x[cols] += dx * min(1.0, 0.1 / size)
    if not trace:
        raise ValueError("Nonfinite arm seed")
    return best, trace


def barrier_profile(settings, solver):
    """Configure one interval's interior point and linear solver, preserving its gates."""
    profile = settings.pmi_restoration_profile
    if profile == "default":
        return settings
    if solver is not None:
        if profile != "low" or getattr(solver, "backend_name", None) != "ci-ddp-merit":
            raise ValueError("Only the low barrier profile supports CI-DDP merit")
        solver.initial_barrier = 1.0e-9
        solver.narrow_barrier_floor = 1.0e-12
        return settings
    if profile == "regularized":
        # Near-dependent terminal contact rows can produce very large multipliers.
        # Change the factorization and the initialization, never the physical
        # constraints, objective, acceptance tests or iteration budget.
        options = dict(settings.options)
        if settings.backend != "ipopt" or options.get("ipopt.linear_solver", "mumps") != "mumps":
            raise ValueError("Regularized restoration requires IPOPT with MUMPS")
        options.update(
            {
                "ipopt.linear_solver": "mumps",
                "ipopt.mu_init": 1.0e-11,
                "ipopt.bound_mult_init_val": 1.0e-3,
                "ipopt.constr_mult_init_max": 0.0,
                "ipopt.slack_bound_push": 1.0e-8,
                "ipopt.slack_bound_frac": 0.1,
                "ipopt.alpha_for_y": "min-dual-infeas",
                "ipopt.jacobian_regularization_value": 1.0e-4,
                "ipopt.min_hessian_perturbation": 1.0e-7,
                "ipopt.mumps_pivtol": 1.0e-4,
            }
        )
        return replace(settings, options=options)
    options = {**settings.options, "ipopt.mu_init": 1.0e-12}
    if profile == "mu-based":
        options["ipopt.bound_mult_init_method"] = "mu-based"
    else:
        options.update({"ipopt.bound_mult_init_val": 1.0e-4, "ipopt.constr_mult_init_max": 0.0})
    return replace(settings, options=options)


def restore(opti, settings, system, fields, seed, witnesses, timings):
    """Transfer a seed after hashing the common starting point. No new constraints."""
    from .implicit_ddp import _indices

    start = process_time()
    Q, V, U = fields
    steps = 10
    if settings.max_iterations <= steps:
        raise ValueError("No correction budget after arm restoration")
    opti.set_initial(Q, seed.q.T)
    opti.set_initial(V, seed.v.T)
    opti.set_initial(U, seed.tau.T)
    for witness, cap, reaction, h in witnesses:
        check = cap.check(reaction / h)
        if check["feasible"]:
            forces = cap.balanced_preload(h * check["finger_forces"], scale=h, fraction=0.001)
            opti.set_initial(witness, forces.ravel())
    x = opti.x
    q = _indices(Q, x).T[1:-1, : system.object_q.start].ravel()
    v = _indices(V, x).T[1:-1, : system.object_v.start].ravel()
    u = _indices(U, x).T.ravel()
    cols = np.r_[q, v, u]
    scales = np.repeat([0.2, 1.0, 10.0], [len(q), len(v), len(u)])
    initial = np.asarray(opti.debug.value(x, opti.initial())).ravel()
    lo, hi = (np.asarray(opti.value(a)).ravel() for a in (opti.lbg, opti.ubg))
    best, trace = project(
        settings.options["jac_g"], opti.value(opti.p), initial, lo, hi, cols, scales, steps, torque=u
    )
    opti.set_initial(x, best)
    elapsed = process_time() - start
    if timings is not None:
        timings["arm_restoration"] = dict(
            cpu_s=elapsed,
            limit=steps,
            primal=trace,
            seed_sha256=sha256(best.astype("<f8").tobytes()).hexdigest(),
        )
    options = dict(settings.options)
    if "ipopt.max_cpu_time" in options:
        options["ipopt.max_cpu_time"] -= elapsed
        if options["ipopt.max_cpu_time"] <= 0.0:
            raise RuntimeError("Restoration exhausted the solver budget")
    return replace(settings, max_iterations=settings.max_iterations - steps, options=options)
