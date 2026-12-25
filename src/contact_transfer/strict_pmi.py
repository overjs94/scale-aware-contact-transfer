"""Shared convergence controls for matched centered PMI comparisons."""
from dataclasses import replace

import numpy as np


def strict_settings(settings):
    """Enforce the same final primal, dual and complementarity tests."""
    tol = settings.tolerance
    return replace(settings, options={**settings.options, 'ipopt.acceptable_iter':0,
        'ipopt.dual_inf_tol':tol, 'ipopt.compl_inf_tol':tol, 'ipopt.constr_viol_tol':tol})


def strict_status(plan, row):
    expected = {'ci-ddp-merit':'strict', 'ipopt':'Solve_Succeeded'}[plan['backend']]
    if (plan['tolerance'] != 1e-6 or 'acceptable_dual' in row
            or row.get('termination') != expected or not 0 <= row.get('dual', np.inf) <= 1e-6
            or not 0 <= row.get('unscaled_dual', 0.) <= 1e-6):
        raise ValueError(f"Strict convergence required at interval {row['index']}")


def small_barrier(options):
    """Interior initialization close to the supplied active contact bounds."""
    return {**options, 'ipopt.mu_init':1e-9, 'ipopt.bound_push':1e-10,
            'ipopt.slack_bound_push':1e-10, 'ipopt.bound_frac':1e-10,
            'ipopt.slack_bound_frac':1e-10, 'ipopt.bound_relax_factor':0.,
            'ipopt.nlp_scaling_method':'none'}
