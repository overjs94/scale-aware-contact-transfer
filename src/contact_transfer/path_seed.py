"""Reduced path timing seeds for a fixed pair of keyframes.

No contact or torque feasibility follows from these scalar shooting problems.
The caller lifts progress to the URDF system and solves the full interval.
"""
import operator

import numpy as np


def progress_seed(steps, duration, method='smooth'):
    """Return normalized path position and physical speed at all nodes."""
    n = operator.index(steps)
    if n < 2 or not np.isfinite(duration) or duration <= 0:
        raise ValueError('At least two positive time steps required')
    h = duration/n
    s = np.linspace(0., 1., n+1)
    if method == 'smooth':
        speed = 30*s**2*(1-s)**2
        position = np.r_[0., np.cumsum(.5*h*(speed[:-1]+speed[1:]))]
        return position/position[-1], speed/position[-1]
    if method not in ('ddp','fddp','minimum_acceleration'):
        raise ValueError(f'Unknown timing seed {method}')
    # Time normalized to [0,1]. The final state is linear in accelerations.
    dt = 1./n
    reach = np.vstack([(n-.5-np.arange(n))*dt**2, np.full(n,dt)])
    goal = np.array([1.,0.])
    if method == 'minimum_acceleration':
        u = np.zeros(n)
    else:
        try:
            import crocoddyl as croc
        except ImportError as exc:
            raise ImportError('Install the optional shooting extra for Crocoddyl') from exc
        A = np.array([[1.,dt],[0.,1.]])
        B = np.array([[.5*dt**2],[dt]])
        # Small running speed cost plus unit acceleration penalty.
        Q = np.diag([0., .1])*dt
        R = np.array([[dt]])
        N = np.zeros((2,1))
        running = croc.ActionModelLQR(A,B,Q,R,N,np.zeros(2),np.zeros(2),np.zeros(1))
        terminal_Q = 1e5*np.eye(2)
        terminal = croc.ActionModelLQR(A,B,terminal_Q,R,N,np.zeros(2),
                                       -terminal_Q@goal,np.zeros(1))
        problem = croc.ShootingProblem(np.zeros(2), [running]*n, terminal)
        cls = croc.SolverFDDP if method == 'fddp' else croc.SolverDDP
        solver = cls(problem)
        if not solver.solve([],[],30):
            raise RuntimeError(f'Crocoddyl {method} timing optimization failed')
        u = np.asarray(solver.us).reshape(n)
    # Minimal Euclidean acceleration correction enforces both hard endpoints.
    # Applied to zero it is the closed-form minimum acceleration solution.
    u += reach.T @ np.linalg.solve(reach@reach.T, goal-reach@u)
    speed = np.r_[0., np.cumsum(u)*dt]
    position = np.r_[0., np.cumsum(.5*dt*(speed[:-1]+speed[1:]))]
    if (not np.isfinite([position,speed]).all() or speed.min() < -1e-10
            or abs(speed[-1]) > 1e-10 or abs(position[-1]-1) > 1e-10):
        raise RuntimeError('Invalid reduced timing solution')
    position[-1], speed[-1] = 1., 0.
    return position, speed/duration
