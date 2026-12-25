"""Shared material coordinates, arm postures and static load witnesses for the docked lift."""

from time import process_time

import casadi as ca
import numpy as np

from .generalized_conic import SupportedPoint, fixed_generalized_margin
from .lie import rotation_cost, rotation_error
from .paper_keyframe import Interface, relative_interface
from .source_transfer import load_source
from .system import planning_effort


def charts(problem):
    from .transfer_lift import GROUPS

    config = problem.case.data
    source = load_source(problem.case.path.parent / config["source_file"])
    scale = source["source_to_target_scale"]
    groups = {r["group_id"]: r for r in source["groups"]}
    return [
        (
            scale * np.array(groups[g]["position"]),
            np.array(groups[g]["tangent_axes"]).T,
            scale * np.array(groups[g]["half_size"]),
        )
        for g in GROUPS
    ]


def check_policy(policy):
    expected = {"geometry_weight", "effort_weight", "posture_weight", "margin_weight", "radius_m"}
    if set(policy) != expected or any(
        type(v) not in (int, float) or not np.isfinite(v) or v <= 0 for v in policy.values()
    ):
        raise ValueError("Expected finite positive target parameters")


def solve_target(problem, seeds, contacts, policy):
    """Optimize one grasp for dwell, lift and departure. Reactions vary by vertex."""
    start = process_time()
    sys = problem.system
    opt = ca.Opti()
    if len(seeds) != 4 or not np.allclose(seeds[0], seeds[1], atol=1.0e-10, rtol=0):
        raise ValueError("Require a stationary first dwell")
    check_policy(policy)
    cost = 0.0
    points = []
    for (origin, B, half), prior in zip(charts(problem), problem.points, strict=True):
        a = opt.variable(len(half))
        opt.set_initial(a, B.T @ (prior - origin) / half)
        opt.subject_to(opt.bounded(-1, a, 1))
        point = origin + B @ (half * a)
        distance = ca.sumsqr((point - prior) / policy["radius_m"])
        opt.subject_to(distance <= 1.0)
        cost += policy["geometry_weight"] * distance
        points.append(point)
    rates = planning_effort(sys)
    neutral = np.eye(3) * [1.0, -1.0, -1.0]
    states = []
    radii = []
    prev = None
    for k in (0, 2, 3):
        seed = seeds[k]
        qo = seed[sys.object_q]
        x = opt.variable(sys.object_q.start)
        state = ca.vertcat(x, qo)
        states.append(state)
        opt.set_initial(x, seed[: x.numel()])
        ref = seed[: x.numel()]
        cost += policy["posture_weight"] * ca.sumsqr(x - ref)
        if prev is not None:
            cost += policy["posture_weight"] * ca.sumsqr(x - prev)
        prev = x
        for r, s in zip(problem.robots, sys.q_slices):
            opt.subject_to(opt.bounded(r.lower, x[s], r.upper))
        g = sys.B.T @ sys.bias(state, ca.DM.zeros(sys.nv))
        # There is no measured contact load at initialization.
        if k == 0:
            opt.subject_to(opt.bounded(-rates, g, rates))
        cost += policy["effort_weight"] * ca.sumsqr(g / sys.effort)
        load = problem.task_load(qo)
        directions = load.E @ load.D @ load.vertices.T
        cols = directions.shape[1]
        rho = opt.variable()
        radii.append(rho)
        opt.set_initial(rho, 1.0)
        opt.subject_to(rho >= 0.0)
        cost -= policy["margin_weight"] * rho
        rhs = ca.repmat(ca.DM(load.nominal), 1, cols) + rho * directions
        tau = ca.repmat(g, 1, cols)
        for j, (contact, point) in enumerate(zip(contacts, points, strict=True)):
            spec = Interface(contact.name, j, contact.frame, "panel", None, None, None, None)
            T, goal, R, J = relative_interface(sys, state, spec, point, ca.DM(contact.basis()))
            departing = k == 3 and contact.name == contacts[-1].name
            if departing:
                goal = goal + R[:, 2] * problem.config["retreat_m"]
            opt.subject_to(T[:3, 3] == goal)
            cap = contact.capability
            if cap.kind == "P":
                opt.subject_to(R[:, :2].T @ T[:3, 2] == 0)
                opt.subject_to(R[:, 2].T @ T[:3, 2] <= -0.5)
            else:
                opt.subject_to(rotation_error(T[:3, :3], R @ neutral) == 0)
                opt.subject_to(rotation_cost(T[:3, :3], R @ neutral) <= 1)
            if departing:
                continue
            if cap.kind == "P":
                f = opt.variable(3, cols)
                opt.set_initial(
                    f, ca.repmat(ca.DM([0.0, 0.0, contact.maintained_normal_min_N + 1.0]), 1, cols)
                )
                opt.subject_to(opt.bounded(contact.maintained_normal_min_N, f[2, :], cap.normal_max))
                opt.subject_to(ca.sum1(f[:2, :] ** 2) <= (cap.mu * f[2, :]) ** 2)
                w = ca.vertcat(ca.DM.zeros(3, cols), f)
            else:
                w = opt.variable(6, cols)
                bounds = ca.repmat(ca.DM(cap.bounds), 1, cols)
                opt.subject_to(opt.bounded(-ca.vec(bounds), ca.vec(w), ca.vec(bounds)))
            generalized = J.T @ w
            rhs += generalized[sys.object_v, :]
            tau -= sys.B.T @ generalized
            cost += 1.0e-7 * ca.sumsqr(w) / cols
        opt.subject_to(ca.vec(rhs) == 0)
        relative = tau / ca.repmat(ca.DM(rates), 1, cols)
        opt.subject_to(opt.bounded(-1, ca.vec(relative), 1))
        cost += policy["effort_weight"] * ca.sumsqr(relative) / cols
    opt.minimize(cost)
    opt.solver(
        "ipopt",
        {"print_time": False},
        {
            "sb": "yes",
            "print_level": 0,
            "max_iter": 200,
            "tol": 1.0e-8,
            "acceptable_iter": 0,
            "bound_relax_factor": 0.0,
            "mu_strategy": "adaptive",
        },
    )
    sol = opt.solve()
    if sol.stats()["return_status"] != "Solve_Succeeded":
        raise RuntimeError("Unverified target solution")
    keys = [sol.value(q).tolist() for q in states]
    return dict(
        solver="ipopt",
        iterations=sol.stats()["iter_count"],
        objective=float(sol.value(cost)),
        cpu_s=process_time() - start,
        prior=problem.points.tolist(),
        positions=[sol.value(p).tolist() for p in points],
        keys=[keys[0], *keys],
        rho=[float(sol.value(r)) for r in radii],
        vertices=cols,
        policy=policy,
    )


def install_target(problem, record, seeds):
    """Rebuild Pinocchio maps and re-certify the recorded optimum before use."""
    from copy import copy

    from .full_validation import numeric_contact
    from .transfer_lift import lift_contacts

    policy = problem.config["joint_target"]
    check_policy(policy)
    if (
        record["policy"] != policy
        or record["prior"] != problem.points.tolist()
        or record["vertices"] != 64
        or record["solver"] != "ipopt"
    ):
        raise ValueError("Wrong target realization input")
    points = np.asarray(record["positions"])
    keys = np.asarray(record["keys"])
    sys = problem.system
    rho = np.asarray(record["rho"])
    if (
        points.shape != problem.points.shape
        or keys.shape != (4, sys.nq)
        or not np.isfinite(points).all()
        or not np.isfinite(keys).all()
        or not np.array_equal(keys[0], keys[1])
        or rho.shape != (3,)
        or not np.isfinite(rho).all()
        or np.any(rho <= 0)
    ):
        raise ValueError("Invalid target record")
    for (o, B, h), prior, pt in zip(charts(problem), problem.points, points, strict=True):
        u = B.T @ (pt - o)
        if (
            np.max(abs(pt - o - B @ u)) > 1.0e-9
            or np.any(abs(u) > h + 1.0e-9)
            or np.linalg.norm(pt - prior) > policy["radius_m"] + 1.0e-9
        ):
            raise ValueError("Target anchor outside material chart")
    candidate = copy(problem)
    candidate.points = points
    contacts = lift_contacts(candidate, 0, problem.config["steps"][0])
    checks = []
    for k, rad in zip((0, 2, 3), rho, strict=True):
        q = keys[k]
        qo = q[sys.object_q]
        np.testing.assert_allclose(qo, seeds[k][sys.object_q], rtol=0, atol=1.0e-11)
        To = problem.case.panel.fk(qo, "panel")
        maps, tmaps, caps = [], [], []
        error = 0.0
        for j, (c, r, s) in enumerate(zip(contacts, problem.robots, sys.q_slices, strict=True)):
            T = r.fk(q[s], c.frame)
            R = To[:3, :3] @ c.basis()
            goal = To[:3, 3] + To[:3, :3] @ points[j]
            released = k == 3 and j == len(contacts) - 1
            if released:
                goal += R[:, 2] * problem.config["retreat_m"]
            point = c.capability.kind == "P"
            orientation = T[:3, 2] + R[:, 2] if point else T[:3, :3] - R @ np.diag([1.0, -1.0, -1.0])
            error = max(
                error,
                np.max(abs(T[:3, 3] - goal)),
                np.max(abs(orientation)),
                np.max(r.lower - q[s]),
                np.max(q[s] - r.upper),
            )
            if released:
                continue
            J = numeric_contact(candidate, c, q)[1]
            X = np.c_[np.zeros((sys.nv, 3)), J.T] if point else J.T
            maps.append(-X[sys.object_v])
            tmaps.append(np.asarray(sys.B).T @ X)
            caps.append(SupportedPoint(c) if point else c.capability)
        g = np.concatenate([r.gravity(q[s]) for r, s in zip(problem.robots, sys.q_slices)])
        if error > 1.0e-7 or (k == 0 and np.any(abs(g) > planning_effort(sys) + 1.0e-7)):
            raise ValueError("Target FK, joint or unloaded effort violation")
        cert = fixed_generalized_margin(
            maps,
            problem.task_load(qo),
            caps,
            torque_maps=tmaps,
            torque_gravity=g,
            effort=planning_effort(sys),
        )
        if not cert["certificate"] or cert["rho"] < rad - 2.0e-6:
            raise ValueError("Uncertified target margin")
        checks.append(
            dict(
                key=k,
                kinematic_residual=float(error),
                capacity=cert["rho"],
                primal=cert["primal_residual"],
                gravity_peak_ratio=float(max(abs(g) / sys.effort)),
            )
        )
    source = dict(problem.source)
    source["scaled_positions_m"] = source["target_positions_m"]
    source["target_positions_m"] = [
        points[next(i for i, c in enumerate(contacts) if c.name == name)].tolist()
        for name in source["source_group_ids"]
    ]
    problem.points = points.copy()
    problem.source = source
    problem.target_record = dict(record, independent=checks)
    return [q.copy() for q in keys]
