"""Optional primal-dual Newton kernels for the same implicit shooting NLP."""
import ctypes
import os

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu

from .implicit_ddp import ImplicitDDP
from .optimization import SolverUnavailableError

# Applies only to the Newton system. Acceptance uses the original constraints.
DUAL_SHIFT = 1.e-10


class SparseNewton(ImplicitDDP):
    """Full sparse primal-dual KKT factorization, without a Riccati recursion."""
    backend_name = 'sparse-kkt'

    def direction(self, states, controls, rows, W, gradient, E, defect, *, start, reg):
        idx = np.concatenate([*states[start:], *controls[start:]])
        A = E[:, idx]
        H = W[idx][:, idx] + reg*sparse.eye(len(idx))
        K = sparse.bmat([[H, A.T], [A, -DUAL_SHIFT*sparse.eye(len(defect))]], format='csc')
        try:
            sol = self.factor_solve(K, -np.r_[gradient[idx], defect], len(idx))
        except RuntimeError as exc:
            raise np.linalg.LinAlgError('Singular sparse KKT') from exc
        if not np.isfinite(sol).all():
            raise np.linalg.LinAlgError('Nonfinite sparse KKT solution')
        step = np.zeros_like(gradient)
        step[idx] = sol[:len(idx)]
        return step, sol[len(idx):]

    @staticmethod
    def factor_solve(matrix, rhs, n_primal):
        return splu(matrix).solve(rhs)


class InertiaNewton(SparseNewton):
    """Symmetric KKT with inertia correction and iterative refinement.

    This uses QDLDL directly, borrowing the inertia test from CALIPSO.
    The outer barrier iterations, line search and NLP remain our own.
    """
    backend_name = 'pdip-qdldl'
    kkt_recovery = True

    def __init__(self, *, batch_readout=True, verbose=False):
        super().__init__(batch_readout=batch_readout, verbose=verbose)
        try:
            from qdldl import Solver
        except ImportError as exc:
            raise SolverUnavailableError('Install the alternative-solvers extra for QDLDL') from exc
        self.factor = Solver

    def factor_solve(self, matrix, rhs, n_primal):
        # H must be positive on the tangent space after regularization.
        # A failed inertia check requests a larger primal shift from solve().
        upper = sparse.triu(matrix, format='csc')
        upper.sort_indices()
        factor = self.factor(upper, upper=True)
        _, d, _ = factor.factors()
        if (not np.isfinite(d).all() or np.count_nonzero(d > 0) != n_primal
                or np.count_nonzero(d < 0) != len(rhs)-n_primal):
            raise np.linalg.LinAlgError('Incorrect KKT inertia')
        sol = factor.solve(rhs)
        for _ in range(3):
            residual = rhs - matrix @ sol
            if np.max(abs(residual)) <= 1e-9*max(1., np.max(abs(rhs))):
                return sol
            sol += factor.solve(residual)
        if np.max(abs(rhs - matrix @ sol)) > 1e-7*max(1., np.max(abs(rhs))):
            raise np.linalg.LinAlgError('Inaccurate QDLDL step')
        return sol


class AligatorDDP(ImplicitDDP):
    """Use the real ProxDDP proximal Riccati kernel inside our barrier method."""
    backend_name = 'ci-ddp-aligator'

    def __init__(self, *, batch_readout=True, verbose=False):
        super().__init__(batch_readout=batch_readout, verbose=verbose)
        try:
            self.kernel = ctypes.CDLL(os.environ['CT_ALIGATOR_LIBRARY']).ct_proximal_lq
        except (KeyError, OSError, AttributeError) as exc:
            raise SolverUnavailableError('Build backends/aligator and set CT_ALIGATOR_LIBRARY') from exc
        integers = np.ctypeslib.ndpointer(np.int32, ndim=1, flags='C_CONTIGUOUS')
        doubles = np.ctypeslib.ndpointer(np.float64, ndim=1, flags='C_CONTIGUOUS')
        self.kernel.argtypes = [ctypes.c_int, ctypes.c_int, integers, integers, doubles,
                                ctypes.c_double, doubles]
        self.kernel.restype = ctypes.c_int

    def direction(self, states, controls, rows, W, gradient, E, defect, *, start, reg):
        def solve(g, e):
            return self._sweep(states, controls, rows, W, g, E, e, start=start, reg=reg)

        step, dy = solve(gradient, defect)
        # A large cost-to-go at a tightly constrained terminal state can
        # lose digits in the forward substitution. Refine against the actual
        # shifted system, excluding the frozen prefix in a measured restart.
        idx = np.concatenate([*states[start:], *controls[start:]])
        for _ in range(2):
            g = W @ step + reg*step + E.T @ dy + gradient
            e = E @ step - DUAL_SHIFT*dy + defect
            if max(np.max(abs(g[idx])), np.max(abs(e), initial=0)) < 1e-9:
                break
            dx, dl = solve(g, e)
            step += dx
            dy += dl
        return step, dy

    def _sweep(self, states, controls, rows, W, gradient, E, defect, *, start, reg):
        ns = states.shape[1]
        stages = range(start, len(controls))
        sizes = np.array([len(controls[i])+ns for i in stages], dtype=np.int32)
        counts = np.array([len(rows[i]) for i in stages], dtype=np.int32)
        blocks = []
        for i in stages:
            idx = np.r_[states[i], controls[i], states[i+1]]
            H = W[idx][:, idx].toarray()
            g = gradient[idx].copy()
            H.flat[::len(idx)+1] += reg
            if i > start:
                # Charge state curvature, regularization and gradient on the left once.
                H[:ns, :ns] = 0.
                g[:ns] = 0.
            blocks.extend((H.ravel(), g, E[rows[i]][:, idx].toarray().ravel(), defect[rows[i]]))
        packed = np.concatenate(blocks, dtype=np.float64)
        dims = sizes.astype(np.int64) + ns
        if (not len(stages) or ns <= 0 or np.any(sizes < ns)
                or packed.size != ((dims + counts)*(dims + 1)).sum()):
            raise ValueError('Invalid proximal LQ stage layout')
        out = np.empty(ns + sizes.sum() + counts.sum())
        if (self.kernel(len(stages), ns, sizes, counts, packed, DUAL_SHIFT, out)
                or not np.isfinite(out).all()):
            raise np.linalg.LinAlgError('Aligator proximal factorization failed')
        step, dy = np.zeros_like(gradient), np.zeros_like(defect)
        step[states[start]] = out[:ns]
        pos = ns
        for i in stages:
            for target, idx in ((step, controls[i]), (step, states[i+1]), (dy, rows[i])):
                target[idx] = out[pos:pos+len(idx)]
                pos += len(idx)
        return step, dy
