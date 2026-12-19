"""Reduced path timing seeds for a fixed pair of keyframes.

No contact or torque feasibility follows from these scalar shooting problems.
The caller lifts progress to the URDF system and solves the full interval.
"""

import operator

import numpy as np


def _constrained_acceleration(croc, A, B, Q, R, N, goal, n):
    """A normalized scalar double integrator with hard boundary conditions."""
    try:
        import mim_solvers
    except ImportError as exc:
        raise ImportError("Install the constrained-shooting extra for mim-solvers CSQP") from exc

    def model(G, lb, ub):
        stage = croc.ActionModelLQR(
            A,
            B,
            Q,
            R,
            N,
            G,
            np.zeros((0, 3)),
            np.zeros(2),
            np.zeros(2),
            np.zeros(1),
            np.zeros(len(lb)),
            np.zeros(0),
        )
        stage.g_lb = np.asarray(lb)
        stage.g_ub = np.asarray(ub)
        return stage

    # Apply bounds to the *next* speed. The last input must realize both
    # terminal conditions, so no soft terminal penalty is needed.
    dynamics = np.hstack([A, B])
    moving = model(dynamics[1:], [0.0], [np.inf])
    last = model(dynamics, goal, goal)
    terminal = croc.ActionModelLQR(A, B, np.zeros_like(Q), R, N, np.zeros(2), np.zeros(2), np.zeros(1))
    problem = croc.ShootingProblem(np.zeros(2), [moving] * (n - 1) + [last], terminal)
    solver = mim_solvers.SolverCSQP(problem)
    solver.max_qp_iters = 10000
    solver.termination_tolerance = 1e-6
    solver.eps_abs, solver.eps_rel = 1e-9, 0.0
    if not solver.solve([], [], 20) or not np.isfinite(solver.KKT) or solver.KKT > 1e-6:
        raise RuntimeError("CSQP progress seed failed its KKT check")
    # Keep the Eigen containers alive until their numeric values are copied.
    states, controls = solver.xs, solver.us
    X = np.array(states, dtype=float, copy=True)
    U = np.array(controls, dtype=float, copy=True).reshape(n, 1)
    defects = X[1:] - X[:-1] @ A.T - U @ B.T
    if (
        not np.isfinite(X).all()
        or not np.isfinite(U).all()
        or max(abs(X[0]).max(), abs(X[-1] - goal).max(), abs(defects).max(), -X[:, 1].min()) > 1e-7
    ):
        raise RuntimeError("CSQP timing dynamics, monotonicity or terminal condition rejected")
    return U.ravel()


def progress_seed(steps, duration, method="smooth"):
    """Return normalized path position and physical speed at all nodes."""
    n = operator.index(steps)
    if n < 2 or not np.isfinite(duration) or duration <= 0:
        raise ValueError("At least two positive time steps required")
    h = duration / n
    s = np.linspace(0.0, 1.0, n + 1)
    if method == "smooth":
        speed = 30 * s**2 * (1 - s) ** 2
        position = np.r_[0.0, np.cumsum(0.5 * h * (speed[:-1] + speed[1:]))]
        return position / position[-1], speed / position[-1]
    if method not in ("ddp", "fddp", "csqp", "minimum_acceleration"):
        raise ValueError(f"Unknown timing seed {method}")
    # Time normalized to [0,1]. The final state is linear in accelerations.
    dt = 1.0 / n
    reach = np.vstack([(n - 0.5 - np.arange(n)) * dt**2, np.full(n, dt)])
    goal = np.array([1.0, 0.0])
    if method == "minimum_acceleration":
        u = np.zeros(n)
    else:
        try:
            import crocoddyl as croc
        except ImportError as exc:
            raise ImportError("Install the optional shooting extra for Crocoddyl") from exc
        A = np.array([[1.0, dt], [0.0, 1.0]])
        B = np.array([[0.5 * dt**2], [dt]])
        # Small running speed cost plus unit acceleration penalty.
        Q = np.diag([0.0, 0.1]) * dt
        R = np.array([[dt]])
        N = np.zeros((2, 1))
        if method == "csqp":
            u = _constrained_acceleration(croc, A, B, Q, R, N, goal, n)
        else:
            running = croc.ActionModelLQR(A, B, Q, R, N, np.zeros(2), np.zeros(2), np.zeros(1))
            terminal_Q = 1e5 * np.eye(2)
            terminal = croc.ActionModelLQR(
                A, B, terminal_Q, R, N, np.zeros(2), -terminal_Q @ goal, np.zeros(1)
            )
            problem = croc.ShootingProblem(np.zeros(2), [running] * n, terminal)
            cls = croc.SolverFDDP if method == "fddp" else croc.SolverDDP
            solver = cls(problem)
            if not solver.solve([], [], 30):
                raise RuntimeError(f"Crocoddyl {method} timing optimization failed")
            u = np.array(solver.us, copy=True).reshape(n)
    # Minimal Euclidean acceleration correction enforces both hard endpoints.
    # Applied to zero it is the closed-form minimum acceleration solution.
    u += reach.T @ np.linalg.solve(reach @ reach.T, goal - reach @ u)
    speed = np.r_[0.0, np.cumsum(u) * dt]
    position = np.r_[0.0, np.cumsum(0.5 * dt * (speed[:-1] + speed[1:]))]
    if (
        not np.isfinite([position, speed]).all()
        or speed.min() < -1e-10
        or abs(speed[-1]) > 1e-10
        or abs(position[-1] - 1) > 1e-10
    ):
        raise RuntimeError("Invalid reduced timing solution")
    position[-1], speed[-1] = 1.0, 0.0
    return position, speed / duration
