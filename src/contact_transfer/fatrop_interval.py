"""Experimental structured multiple shooting for the existing implicit transcription.

For each step introduce a copy w_k of x_{k+1}. The explicit transition is
x_{k+1} - w_k = 0. All original implicit dynamics and contact rows are local
constraints on (x_k, u_k, w_k). Elimination recovers the original NLP exactly.
"""
import casadi as ca
import numpy as np

from .implicit_ddp import _flat, _partition, _Solution, stages
from .optimization import NLPRejectedError, SolverUnavailableError


def lift_ocp(x, f, g, lo, hi, seed, states, controls):
    n = len(controls)
    nx = states.shape[1]
    J = ca.jacobian(g, x)
    H = ca.hessian(f, x)[0]
    owner = _partition(states, controls, J, H)
    # Costs must already be local in (x_k,u_k), including a terminal state cost.
    stage = np.empty(x.numel(), dtype=int)
    for k, cols in enumerate(states):
        stage[cols] = k
    for k, cols in enumerate(controls):
        stage[cols] = k
    a, b = H.sparsity().get_triplet()
    if np.any(stage[a] != stage[b]):
        raise ValueError("FATROP needs stage-local costs")
    columns, copies = [], []
    for k, u in enumerate(controls):
        columns.extend([states[k], u, states[k+1]])
        copies.extend([False]*(nx+len(u)) + [True]*nx)
    columns.append(states[-1])
    copies.extend([False]*nx)
    order = np.concatenate(columns)
    y = ca.MX.sym('lifted', len(order))
    restore = np.flatnonzero(~np.array(copies))
    restore = restore[np.argsort(order[restore])]
    aux = np.flatnonzero(copies).reshape(n, nx)
    original = y[restore]
    # Even/odd steps have disjoint next-state substitutions within a batch.
    # Partitioning verifies that a row can only see its two adjacent nodes.
    blocks = [None]*n
    for parity in (0, 1):
        group = np.flatnonzero(owner % 2 == parity)
        if not len(group):
            continue
        indices = restore.copy()
        indices[states[parity+1::2]] = aux[parity::2]
        expr = ca.substitute(g[group], x, y[indices])
        for k in range(parity, n, 2):
            blocks[k] = expr[np.flatnonzero(owner[group] == k)]
    rows, lower, upper, ng = [], [], [], []
    for k, expr in enumerate(blocks):
        idx = np.flatnonzero(owner == k)
        ng.append(len(idx))
        rows.append(original[states[k+1]] - y[aux[k]])
        if len(idx):
            rows.append(expr)
        lower.extend([np.zeros(nx),lo[idx]])
        upper.extend([np.zeros(nx),hi[idx]])
    problem = dict(x=y, f=ca.substitute(f, x, original), g=ca.vertcat(*rows))
    structure = dict(structure_detection='manual', N=n, nx=[nx]*(n+1),
                     nu=[len(u)+nx for u in controls]+[0], ng=ng+[0])
    return problem, structure, dict(x0=seed[order], lbg=np.concatenate(lower),
                                    ubg=np.concatenate(upper)), restore


class FatropInterval:
    backend_name = "fatrop-ocp"
    batch_readout = True

    def __call__(self, opti, Q, V, U, H, apertures, impulses, ends, settings):
        if not ca.has_nlpsol("fatrop"):
            raise SolverUnavailableError("CasADi FATROP plugin required")
        indices = stages(opti, Q, V, U, H, apertures, ends)
        x = opti.x
        f, g = ca.substitute([opti.f, opti.g], [opti.p], [ca.DM(opti.value(opti.p))])
        lo, hi = (_flat(opti.value(v)) for v in (opti.lbg, opti.ubg))
        seed = _flat(opti.debug.value(x, opti.initial()))
        problem, structure, inputs, restore = lift_ocp(x, f, g, lo, hi, seed, *indices)
        solver = ca.nlpsol("interval", "fatrop", problem, dict(
            **structure, print_time=settings.verbose, error_on_fail=False,
            fatrop=dict(max_iter=min(1000, settings.max_iterations), tol=settings.tolerance,
                        print_level=1 if settings.verbose else 0)))
        result = solver(**inputs)
        stats = solver.stats()
        if not stats["success"]:
            raise NLPRejectedError(self.backend_name, str(stats.get("return_status")))
        lifted = _flat(result["x"])
        values = lifted[restore]
        raw = _flat(ca.Function("original_rows", [x], [g])(values))
        new = _flat(result["g"])
        residual = float(max(0., np.max(lo-raw), np.max(raw-hi),
                             np.max(inputs["lbg"]-new), np.max(new-inputs["ubg"])))
        if (not np.isfinite(np.r_[lifted, raw, new, float(result["f"])]).all()
                or residual > settings.acceptance_tolerance):
            raise NLPRejectedError(self.backend_name, f"unlifted residual {residual}")
        return _Solution(opti, values, int(stats.get("iter_count", -1))), residual
