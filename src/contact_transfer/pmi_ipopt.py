"""Optional two-phase correction on one centered PMI transcription."""
from dataclasses import replace
from hashlib import sha256
from time import process_time

import casadi as ca
import numpy as np

from .optimization import NLPRejectedError, solve


def predictor_curvature(opti, jacobian):
    """Diagonal objective curvature plus local inequality curvature.

    A three-component Coulomb impulse needs at most three structural
    columns. Keep *all* inequality rows of that size, without relying on
    contact names, the number of arms, or an assumed active set.
    """
    x, p = opti.x, opti.p
    sigma, lam = ca.MX.sym('sigma'), ca.MX.sym('lam', opti.ng)
    lo, hi = (np.asarray(opti.value(t)).ravel() for t in (opti.lbg, opti.ubg))
    rows = jacobian.sparsity_out(1).get_triplet()[0]
    width = np.bincount(rows, minlength=opti.ng)
    selected = np.flatnonzero((lo != hi) & (width <= 3))
    diagonal = ca.fabs(ca.diag(ca.hessian(opti.f, x)[0]))
    H = sigma * ca.diag(diagonal)
    if len(selected):
        g = opti.g
        small = ca.vertcat(*[g[int(i)] for i in selected])
        H += ca.hessian(ca.dot(lam[selected], small), x)[0]
    H += 1.e-8 * ca.DM.eye(opti.nx)
    return ca.Function('hess_lag', [x, p, sigma, lam], [ca.triu(H)]), len(selected)


def kkt_residuals(opti, sol, multipliers=None):
    """Re-evaluate the original NLP with direct AD and signed Opti multipliers."""
    x, lam = opti.x, opti.lam_g
    gradient = ca.gradient(opti.f, x) + ca.jtimes(opti.g, x, lam, True)
    stationarity = ca.Function('stationarity', [x, opti.p, lam], [gradient])
    y = np.asarray(sol.value(lam) if multipliers is None else multipliers).ravel()
    g, lo, hi = (np.asarray(sol.value(t)).ravel() for t in (opti.g, opti.lbg, opti.ubg))
    grad = np.asarray(stationarity(sol.value(x), sol.value(opti.p), y)).ravel()
    if not (np.isfinite(y).all() and np.isfinite(g).all() and np.isfinite(grad).all()):
        raise ValueError('Nonfinite PMI KKT data')
    # Upper multipliers are positive. Check missing bounds separately.
    up, low = np.maximum(y, 0.), np.maximum(-y, 0.)
    a = (lo != hi) & np.isfinite(lo)
    b = (lo != hi) & np.isfinite(hi)
    return dict(primal=float(max(0., np.max(g-hi), np.max(lo-g))),
                stationarity=float(np.max(abs(grad))),
                dual_sign=float(max(up[~np.isfinite(hi)].max(initial=0.),
                                    low[~np.isfinite(lo)].max(initial=0.))),
                complementarity=float(max(abs(low[a]*(g[a]-lo[a])).max(initial=0.),
                                          abs(up[b]*(hi[b]-g[b])).max(initial=0.))))


def _predict(opti, settings, timings):
    """Run only the common predictor. Never return its iterate as a solution."""
    cap = settings.ipopt_predictor_iterations
    if settings.backend != 'ipopt' or not 0 < cap < settings.max_iterations:
        raise ValueError('Require IPOPT and a positive predictor budget below the total')
    start = process_time()
    options = {**settings.options, 'ipopt.mu_strategy':'monotone', 'ipopt.mu_init':1.e-9,
               'ipopt.bound_push':1.e-10, 'ipopt.bound_frac':1.e-10,
               'ipopt.slack_bound_push':1.e-10, 'ipopt.slack_bound_frac':1.e-10,
               'ipopt.nlp_scaling_method':'none', 'ipopt.bound_relax_factor':0.,
               'ipopt.acceptable_iter':0, 'ipopt.alpha_for_y':'min-dual-infeas'}
    for key in ('dual_inf_tol', 'constr_viol_tol', 'compl_inf_tol'):
        options['ipopt.'+key] = min(options.get('ipopt.'+key, settings.tolerance), settings.tolerance)
    # The two phases must share the caller's budget. An explicit plugin
    # option would otherwise override SolverSettings.max_iterations.
    if 'ipopt.max_iter' in options:
        raise ValueError('Set the staged iteration budget through max_iterations')
    options['ipopt.tol'] = min(options.get('ipopt.tol', settings.tolerance), settings.tolerance)
    trial = opti.copy()
    H, count = predictor_curvature(trial, options['jac_g'])
    pre = {**options, 'hess_lag':H, 'ipopt.slack_bound_push':1.e-8, 'ipopt.slack_bound_frac':.1,
           'ipopt.bound_mult_init_val':1.e-3, 'ipopt.constr_mult_init_max':0.}
    if 'ipopt.max_cpu_time' in pre:
        pre['ipopt.max_cpu_time'] -= process_time()-start
        if pre['ipopt.max_cpu_time'] <= 0:
            raise NLPRejectedError('ipopt', 'Maximum_CpuTime_Exceeded')
    try:
        seed, _ = solve(trial, replace(settings, options=pre, max_iterations=cap, diagnostics_path=None))
    except NLPRejectedError as error:
        if error.status != 'Maximum_Iterations_Exceeded':
            raise
        seed = trial.debug
    stats = seed.stats()
    steps = stats['iter_count']
    if (stats['return_status'] not in ('Maximum_Iterations_Exceeded', 'Solve_Succeeded')
            or not 0 <= steps <= cap
            or (stats['return_status'] == 'Maximum_Iterations_Exceeded' and steps != cap)):
        raise NLPRejectedError('ipopt', stats['return_status'])
    x, y = [np.asarray(seed.value(t), dtype='<f8').ravel() for t in (trial.x, trial.lam_g)]
    if not np.isfinite(x).all() or not np.isfinite(y).all():
        raise ValueError('Nonfinite IPOPT predictor')
    opti.set_initial(opti.x, x)
    opti.set_initial(opti.lam_g, y)
    elapsed = process_time()-start
    if timings is not None:
        timings['ipopt_predictor'] = dict(limit=cap, iterations=steps, status=stats['return_status'],
            cpu_s=elapsed, selected_rows=count, primal_sha256=sha256(x.tobytes()).hexdigest(),
            dual_sha256=sha256(y.tobytes()).hexdigest())
    if 'ipopt.max_cpu_time' in options:
        options['ipopt.max_cpu_time'] -= elapsed
        if options['ipopt.max_cpu_time'] <= 0:
            raise NLPRejectedError('ipopt', 'Maximum_CpuTime_Exceeded')
    return steps, y, replace(settings, options=options, max_iterations=settings.max_iterations-steps,
                             ipopt_predictor_iterations=0)


def staged_solve(opti, settings, timings=None, *, corrector=None):
    """Correct an IPOPT predictor with exact IPOPT or a CI-DDP merit sweep."""
    steps, dual, remaining = _predict(opti, settings, timings)
    if corrector is not None:
        # CI-DDP splits the signed constraint multipliers and initializes slacks
        # for its own interior-point iteration.
        sol, multipliers = corrector(remaining, dual)
        if sol.stats()['iter_count'] <= 0:
            raise ValueError('No CI-DDP correction performed')
        checks = kkt_residuals(opti, sol, multipliers)
        if timings is not None:
            timings.update(kkt=checks, predictor_transfer='primal_dual')
        if max(checks.values()) > settings.tolerance:
            raise ValueError(f'Strict CI-DDP KKT check failed {checks}')
        return sol, checks['primal'], steps
    options = remaining.options
    options.update({'ipopt.mu_init':5.e-10, 'ipopt.warm_start_init_point':'yes',
                    'ipopt.warm_start_mult_bound_push':1.e-9,
                    'ipopt.warm_start_slack_bound_push':1.e-10, 'ipopt.warm_start_slack_bound_frac':.1,
                    'ipopt.recalc_y':'yes', 'ipopt.recalc_y_feas_tol':1.e-4})
    sol, residual = solve(opti, remaining)
    if sol.stats()['return_status'] != 'Solve_Succeeded':
        raise NLPRejectedError('ipopt', sol.stats()['return_status'])
    checks = kkt_residuals(opti, sol)
    if timings is not None:
        timings['kkt'] = checks
    if max(checks.values()) > settings.tolerance:
        raise ValueError(f'Strict IPOPT KKT check failed {checks}')
    return sol, residual, steps
