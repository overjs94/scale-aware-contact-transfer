"""Equilibrated primal-dual Riccati steps for the implicit shooting problem."""
from dataclasses import dataclass
import warnings

import numpy as np
from scipy import linalg

from .implicit_ddp import ImplicitDDP, _norm
from .proximal_lq import DUAL_SHIFT


@dataclass
class _Stage:
    state: np.ndarray
    action: np.ndarray
    rows: np.ndarray
    coupling: np.ndarray
    scale: np.ndarray
    lu: tuple
    feedback: np.ndarray

    def solve(self, rhs):
        return -self.scale * linalg.lu_solve(self.lu, self.scale * rhs, check_finite=False)


def _factor(matrix, n_eq, coupling):
    # Symmetric Ruiz equilibration. D K D has the same inertia as K.
    scale = np.ones(len(matrix))
    for _ in range(3):
        norms = np.max(abs(matrix), axis=1)
        if not np.all(np.isfinite(norms) & (norms > 0)):
            raise np.linalg.LinAlgError('Invalid Riccati pivot')
        d = 1./np.sqrt(norms)
        scale *= d
        matrix *= d[:, None]*d

    # With the negative dual block, the reduced primal block must be SPD.
    ev = linalg.eigvalsh(matrix, check_finite=False)
    if ev[n_eq] <= 0 or (n_eq and ev[n_eq-1] >= 0):
        raise np.linalg.LinAlgError('Incorrect stage KKT inertia')
    with warnings.catch_warnings():
        warnings.simplefilter('error', linalg.LinAlgWarning)
        try:
            lu = linalg.lu_factor(matrix, check_finite=False)
        except linalg.LinAlgWarning as exc:
            raise np.linalg.LinAlgError('Singular stage KKT') from exc
    feedback = -scale[:, None]*linalg.lu_solve(lu, scale[:, None]*coupling, check_finite=False)
    return scale, lu, feedback


def _backward(states, controls, rows, W, E, start, reg):
    ns = states.shape[1]
    value = np.zeros((ns, ns))
    stages = []
    for i in reversed(range(start, len(controls))):
        # Each state diagonal belongs to the stage on its left. At the
        # root the initial state is itself an equality-constrained decision.
        nx = ns if i > start else 0
        idx = np.r_[states[i], controls[i], states[i+1]]
        r = rows[i]
        w = idx[nx:]
        H = W[w][:, idx].toarray()
        H[-ns:, -ns:] += value
        A = E[r][:, idx].toarray()
        matrix = np.block([[H[:, nx:] + reg*np.eye(len(w)), A[:, nx:].T],
                           [A[:, nx:], -DUAL_SHIFT*np.eye(len(r))]])
        B = np.vstack((H[:, :nx], A[:, :nx]))
        scale, lu, feedback = _factor(matrix, len(r), B)
        value = B.T @ feedback
        value = .5*(value+value.T)
        stages.append(_Stage(idx[:nx], w, r, B, scale, lu, feedback))
    return stages


def _sweep(stages, gradient, defect, ns):
    linear = np.zeros(ns)
    offsets = []
    for block in stages:
        h = gradient[block.action].copy()
        h[-ns:] += linear
        offset = block.solve(np.r_[h, defect[block.rows]])
        linear = block.coupling.T @ offset
        offsets.append(offset)

    step = np.zeros_like(gradient)
    dy = np.zeros_like(defect)
    for block, offset in zip(reversed(stages), reversed(offsets)):
        solution = offset + block.feedback @ step[block.state]
        n = len(block.action)
        step[block.action], dy[block.rows] = solution[:n], solution[n:]
    return step, dy


class ProximalRiccati(ImplicitDDP):
    """Interior-point DDP with local primal-dual elimination and residual checks."""
    backend_name = 'ci-ddp-prox'
    kkt_recovery = True
    # Bound the initial barrier multiplier by one at the 1e-7 slack push.
    # Retain the ordinary barrier floor even for narrow contact bands.
    initial_barrier = 1e-7
    narrow_barrier_floor = 1e-9

    def riccati_summary(self):
        return dict(termination=self.history[-1].copy(),
                    refinements=sum(h.get('refinements', 0) for h in self.history),
                    peak_linear_dual=max(h.get('linear_dual', 0.) for h in self.history),
                    peak_linear_primal=max(h.get('linear_primal', 0.) for h in self.history),
                    peak_reg=max(h.get('reg', 0.) for h in self.history))

    def direction(self, states, controls, rows, W, gradient, E, defect, *, start, reg):
        stages = _backward(states, controls, rows, W, E, start, reg)
        active = np.concatenate([s.action for s in stages])
        ns = states.shape[1]
        step, dy = _sweep(stages, gradient, defect, ns)
        # Check both equations in original units. Reuse the stage factors
        # for refinement, omitting frozen prefix columns on a feedback solve.
        for refinement in range(4):
            g = W @ step + reg*step + E.T @ dy + gradient
            e = E @ step - DUAL_SHIFT*dy + defect
            residual = np.array([_norm(g[active]), _norm(e)])
            if not np.all(np.isfinite(residual)):
                raise np.linalg.LinAlgError('Nonfinite Riccati step')
            if max(residual) <= 1.e-9 or refinement == 3:
                break
            dx, dl = _sweep(stages, g, e, ns)
            step += dx
            dy += dl
        if np.any(residual > 1.e-7*np.maximum(1., [_norm(gradient[active]), _norm(defect)])):
            raise np.linalg.LinAlgError('Inaccurate Riccati step')
        if self.history:
            self.history[-1].update(linear_dual=float(residual[0]),
                                    linear_primal=float(residual[1]), refinements=refinement)
        return step, dy


class MeritRiccati(ProximalRiccati):
    """Evaluate merit after the same slack reset used by accepted steps."""
    backend_name = 'ci-ddp-merit'
    consistent_slack_merit = True
