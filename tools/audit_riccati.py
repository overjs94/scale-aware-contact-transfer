"""Replay a recorded initial CI-DDP linearization without building a robot graph."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy import linalg, sparse

from contact_transfer.implicit_ddp import backward_forward
from contact_transfer.proximal_lq import DUAL_SHIFT
from contact_transfer.proximal_riccati import ProximalRiccati


def audit(path, reg, *, spectra=False):
    def matrix(name, shape):
        return sparse.csr_matrix(tuple(data[f'{name}_{attr}']
                                       for attr in ('data', 'indices', 'indptr')), shape=shape)

    with np.load(path, allow_pickle=False) as data:
        g, e = data['g'], data['e']
        states, controls, owner = data['states'], data['controls'], data['owner']
        W = matrix('W', (len(g), len(g)))
        E = matrix('E', (len(e), len(g)))
    rows = [np.flatnonzero(owner == i) for i in range(len(controls))]
    result = dict(reg=reg, equalities=len(e), variables=len(g))
    if spectra:
        jac = E.toarray()
        for tag, J in [('raw', jac), ('row_max', jac/np.abs(jac).max(axis=1, keepdims=True))]:
            s = linalg.svdvals(J)
            result[tag] = dict(largest=float(s[0]), smallest=float(s[-1]),
                               condition=float(s[0]/s[-1]))
    for label, solve, delta in [('svd', backward_forward, 0.),
                                ('prox', ProximalRiccati().direction, DUAL_SHIFT)]:
        try:
            dx, dy = solve(states, controls, rows, W, g, E, e, start=0, reg=reg)
        except np.linalg.LinAlgError as exc:
            result[label] = dict(rejection=str(exc))
            continue
        primal = E@dx + e
        dual = W@dx + reg*dx + E.T@dy + g
        result[label] = dict(dual_shift=delta, stationarity=float(max(abs(dual))),
                             equality=float(max(abs(primal))),
                             shifted_equality=float(max(abs(primal-delta*dy))))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--reg', type=float, required=True)
    parser.add_argument('--spectra', action='store_true')
    args = parser.parse_args()
    print(json.dumps(audit(args.path, args.reg, spectra=args.spectra), indent=2, allow_nan=False))
