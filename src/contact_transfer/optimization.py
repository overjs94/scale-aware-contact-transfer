"""Shared NLP configuration and independent primal-residual acceptance."""

from dataclasses import dataclass, field, replace
from functools import lru_cache

import casadi as ca
import numpy as np

TIMING_SEEDS = ('smooth', 'minimum_acceleration', 'ddp', 'fddp', 'csqp')
TARGET_PROFILES = ('base', 'expand', 'spral', 'expand-spral', 'bounds', 'expand-bounds',
                   'monotone', 'expand-monotone', 'retry-monotone')
SQP_QP = {'sqp-daqp': 'daqp', 'sqp-osqp': 'osqp', 'sqp-qrqp': 'qrqp',
          'sqp-proxqp': 'proxqp'}
NLP_BACKENDS = ('ipopt', 'snopt', 'sleqp', *SQP_QP)
EXPERIMENTAL_NLP_BACKENDS = ('fatrop',)


# Each factory receives the same transcription and contact schedule.
def _new_ddp(settings):
    from .implicit_ddp import ImplicitDDP
    return ImplicitDDP(batch_readout=True,verbose=settings.verbose)


def _new_ddp_prox(settings):
    from .proximal_riccati import ProximalRiccati
    return ProximalRiccati(batch_readout=True, verbose=settings.verbose)


def _new_ddp_merit(settings):
    from .proximal_riccati import MeritRiccati
    return MeritRiccati(batch_readout=True, verbose=settings.verbose)


def _new_ddp_cost(settings):
    from .implicit_ddp import ImplicitDDP
    return ImplicitDDP(batch_readout=True,verbose=settings.verbose,cost_curvature=True)


def _new_ddp_refresh(settings):
    from .implicit_ddp import ImplicitDDP
    return ImplicitDDP(batch_readout=True,verbose=settings.verbose,reuse_curvature=True)


def _new_ddp_cse(settings):
    from .implicit_ddp import ImplicitDDP
    return ImplicitDDP(batch_readout=True, verbose=settings.verbose, common_subexpressions=True)


def _new_fatrop_ocp(settings):
    from .fatrop_interval import FatropInterval
    return FatropInterval()


def _new_ddp_sx(settings):
    from .implicit_ddp import ImplicitDDP
    return ImplicitDDP(batch_readout=True, verbose=settings.verbose, expand_graph=True)


def _new_aligator(settings):
    from .proximal_lq import AligatorDDP
    return AligatorDDP(batch_readout=True, verbose=settings.verbose)


def _new_sparse(settings):
    from .proximal_lq import SparseNewton
    return SparseNewton(batch_readout=True, verbose=settings.verbose)


def _new_ldl(settings):
    from .proximal_lq import InertiaNewton
    return InertiaNewton(batch_readout=True, verbose=settings.verbose)


INTERVAL_FACTORIES = {'ci-ddp': _new_ddp, 'ci-ddp-prox': _new_ddp_prox,
                      'ci-ddp-merit': _new_ddp_merit, 'ci-ddp-cost': _new_ddp_cost,
                      'ci-ddp-refresh': _new_ddp_refresh, 'ci-ddp-cse': _new_ddp_cse,
                      'ci-ddp-aligator': _new_aligator, 'sparse-kkt': _new_sparse,
                      'pdip-qdldl': _new_ldl,
                      'ci-ddp-sx': _new_ddp_sx, 'fatrop-ocp': _new_fatrop_ocp}
INTERVAL_BACKENDS = ('inherit', *INTERVAL_FACTORIES, *NLP_BACKENDS)
STAGEWISE_BACKENDS = ('ipopt', 'ci-ddp', 'ci-ddp-prox', 'ci-ddp-merit', 'ci-ddp-refresh', 'sparse-kkt')
INTERVAL_DERIVATIVES = ('global', 'stagewise', 'implicit-sx')
INTERVAL_POLICIES = ('auto', 'transcribe', 'compact')


class SolverUnavailableError(RuntimeError):
    """A selected backend must never silently switch to a different solver."""


class NLPRejectedError(RuntimeError):
    def __init__(self, backend, status):
        self.backend, self.status = backend, status
        super().__init__(f'NLP rejected [{backend}]: {status}')


@lru_cache(maxsize=None)
def backend_available(backend):
    if backend in SQP_QP:
        return bool(ca.has_nlpsol('sqpmethod') and ca.has_conic(SQP_QP[backend]))
    if backend not in NLP_BACKENDS+EXPERIMENTAL_NLP_BACKENDS:
        return False
    return bool(ca.has_nlpsol(backend))


@dataclass
class SolverSettings:
    max_iterations: int = 1500
    tolerance: float = 1e-8
    acceptance_tolerance: float = 2e-6
    verbose: bool = False
    backend: str = "ipopt"
    options: dict = field(default_factory=dict)
    diagnostics_path: str | None = None
    allow_experimental: bool = False
    interval_seed: str = 'smooth'
    target_profile: str = 'base'
    interval_backend: str = 'inherit'
    interval_policy: str = 'auto'
    interval_derivatives: str = 'global'
    pmi_work_form: str = 'direct'
    pmi_integration_scale: float = 1.
    pmi_tight_work: bool = False
    pmi_analytic_work: bool = False
    ipopt_predictor_iterations: int = 0
    pmi_restoration_profile: str = "default"

    def __post_init__(self):
        if self.pmi_restoration_profile not in ('default','low','mu-based','regularized'):
            raise ValueError('Unknown arm restoration barrier profile')
        if type(self.ipopt_predictor_iterations) is not int or self.ipopt_predictor_iterations < 0:
            raise ValueError('Nonnegative IPOPT predictor iteration count required')
        if not np.isfinite(self.pmi_integration_scale) or self.pmi_integration_scale <= 0:
            raise ValueError('Positive finite PMI integration scale required')
        if self.pmi_work_form not in ('direct', 'bounded', 'bounded-projection'):
            raise ValueError('Unknown PMI work formulation')
        if self.interval_derivatives not in INTERVAL_DERIVATIVES:
            raise ValueError(f'Expected interval derivatives in {INTERVAL_DERIVATIVES}')
        if self.interval_backend not in INTERVAL_BACKENDS:
            raise ValueError(f'interval_backend must be one of {INTERVAL_BACKENDS}')
        if self.interval_policy not in INTERVAL_POLICIES:
            raise ValueError(f'interval_policy must be one of {INTERVAL_POLICIES}')
        if self.target_profile not in TARGET_PROFILES:
            raise ValueError(f'target_profile must be one of {TARGET_PROFILES}')
        if self.target_profile != 'base' and self.backend != 'ipopt':
            raise ValueError('Optional target profiles require IPOPT')
        if self.interval_seed not in TIMING_SEEDS:
            raise ValueError(f'interval_seed must be one of {TIMING_SEEDS}')
        if self.backend not in NLP_BACKENDS+EXPERIMENTAL_NLP_BACKENDS:
            raise ValueError(f'backend must be one of {NLP_BACKENDS}')
        if self.backend in EXPERIMENTAL_NLP_BACKENDS and not self.allow_experimental:
            raise ValueError('FATROP is experimental and failed CITO native qualification; use an isolated process and explicitly allow_experimental')
        if (self.max_iterations <= 0 or not np.isfinite([self.tolerance,self.acceptance_tolerance]).all()
                or self.tolerance <= 0 or self.acceptance_tolerance <= 0):
            raise ValueError('Positive iteration budget and finite positive tolerances required')

    def for_interval(self, custom=None):
        """Return the numerical profile and a fresh structured solver per interval."""
        name = self.interval_backend
        if custom is not None:
            if name != 'inherit':
                raise ValueError('Specify a solver instance or interval_backend, not both')
            return self, custom
        if name in INTERVAL_FACTORIES:
            return self, INTERVAL_FACTORIES[name](self)
        if name in ('inherit', self.backend):
            return self, None
        # Backend-specific plugin options must never leak to a different NLP.
        return replace(self, backend=name, target_profile='base',
                       options={'expand': self.options.get('expand',False)}), None

    def for_target(self):
        """Apply the keyframe profile on a copy. CITO retains the original options."""
        options = dict(self.options)
        if self.target_profile == 'retry-monotone':
            options['ipopt.mu_strategy'] = 'adaptive'
        if self.target_profile in ('expand', 'expand-spral', 'expand-bounds', 'expand-monotone'):
            options['expand'] = True
        if self.target_profile in ('monotone', 'expand-monotone'):
            options['ipopt.mu_strategy'] = 'monotone'
        if self.target_profile in ('bounds', 'expand-bounds'):
            options.update(simple_bound_options())
        if self.target_profile in ('spral', 'expand-spral'):
            options['ipopt.linear_solver'] = 'spral'
        return replace(self, options=options)


def coupled_target_attempt(settings, realize):
    """Retry a failed IPOPT step once from the identical original seed."""
    from pathlib import Path
    from time import process_time

    if settings.target_profile != 'retry-monotone':
        return realize(settings)
    start = process_time()
    try:
        return realize(settings)
    except NLPRejectedError as error:
        if error.backend != 'ipopt' or error.status != 'Error_In_Step_Computation':
            raise
        options = dict(settings.options)
        if 'ipopt.max_cpu_time' in options:
            options['ipopt.max_cpu_time'] -= process_time()-start
            if options['ipopt.max_cpu_time'] <= 0:
                raise
        path = settings.diagnostics_path
        if path:
            path = str(Path(path).with_suffix('.retry.json'))
        retry = replace(settings, target_profile='monotone', options=options,
                        diagnostics_path=path).for_target()
        key = realize(retry)
        key.target_provenance = dict(getattr(key, 'target_provenance', {}),
                                     method='coupled_target_NLP',
                                     first_attempt_status=error.status,
                                     retry_profile=retry.target_profile,
                                     restart='original_seed')
        return key


def simple_bound_options():
    # Preserve equality multipliers for variables fixed by coincident bounds.
    return {'detect_simple_bounds': True, 'ipopt.fixed_variable_treatment': 'make_constraint'}


def equality(opti, expression):
    """Add nonconstant equality rows and reject inconsistent constant rows."""
    expression = ca.vec(expression)
    if isinstance(expression, ca.DM):
        if not np.isfinite(np.asarray(expression)).all() or np.any(abs(np.asarray(expression)) > 1e-10):
            raise ValueError("inconsistent constant equality")
        return
    # MX function calls and dense zero blocks can hide identically zero rows.
    # SX expansion discovers them without a tolerance-based numerical rank test.
    symbols = ca.symvar(expression)
    f = ca.Function("equality_simplification", symbols, [expression]).expand()
    sx = [ca.SX.sym(s.name(), s.sparsity()) for s in symbols]
    simplified = f.call(sx)[0]
    # One structural sweep for all output rows, including nonsmooth terms.
    # Keep the original MX graph and column-major row order for the solver.
    active = (np.asarray(ca.which_depends(simplified, ca.veccat(*sx), 1, True))
              if sx else np.zeros(expression.numel(), dtype=bool))
    if not active.all():
        constants = np.asarray(ca.evalf(simplified[np.flatnonzero(~active).tolist()]))
        if not np.isfinite(constants).all() or np.any(abs(constants) > 1e-10):
            raise ValueError("inconsistent constant equality")
    if active.any():
        rows = expression if active.all() else expression[np.flatnonzero(active).tolist()]
        opti.subject_to(rows == 0)


def sqp_options(settings):
    """Exact-Hessian CasADi SQP with regularized convex QP subproblems."""
    qp = SQP_QP[settings.backend]
    verbose = settings.verbose
    sub = {'print_problem': False, 'error_on_fail': True}
    if qp == 'osqp':
        sub['osqp'] = dict(verbose=verbose, eps_abs=settings.tolerance,
                           eps_rel=settings.tolerance, max_iter=10000, polish=True)
    elif qp == 'qrqp':
        sub.update(print_header=verbose, print_iter=verbose, print_info=verbose)
    elif qp == 'proxqp':
        sub['proxqp'] = dict(verbose=verbose, eps_abs=settings.tolerance,
                             eps_rel=settings.tolerance, max_iter=10000)
    else:
        sub['daqp'] = dict(primal_tol=settings.tolerance, dual_tol=settings.tolerance)
    return dict(expand=True, qpsol=qp, qpsol_options=sub, print_time=verbose,
                max_iter=settings.max_iterations, tol_pr=settings.tolerance,
                tol_du=settings.tolerance, convexify_strategy='regularize',
                convexify_margin=1e-8, print_header=verbose,
                print_iteration=verbose, print_status=verbose)


def solve(opti, settings=None):
    settings = settings or SolverSettings()
    if not backend_available(settings.backend):
        raise SolverUnavailableError(f'Selected NLP backend {settings.backend} is unavailable; install its CasADi plugin and required runtime/license')
    options = sqp_options(settings) if settings.backend in SQP_QP else {
        "expand": True, "print_time": settings.verbose,
        "ipopt.print_level": 5 if settings.verbose else 0,
        "ipopt.sb": "yes", "ipopt.max_iter": settings.max_iterations,
        "ipopt.tol": settings.tolerance,
        "ipopt.acceptable_tol": settings.tolerance*10,
        "ipopt.bound_relax_factor": 0,
    } if settings.backend == "ipopt" else {
        "expand": False, "print_time": settings.verbose,
        "max_iter": settings.max_iterations, "print_level": 3 if settings.verbose else 0,
        "sleqp": dict(feas_tol=settings.tolerance, stat_tol=settings.tolerance,
                      slack_tol=settings.tolerance),
    } if settings.backend == "sleqp" else {
        'expand': True, 'print_time': settings.verbose, 'structure_detection': 'none',
        'fatrop': {'tol': settings.tolerance, 'max_iter': settings.max_iterations,
                   'print_level': 1 if settings.verbose else 0},
    } if settings.backend == 'fatrop' else {
        "expand": True, "print_time": settings.verbose,
        "snopt": {"Major_iterations_limit": settings.max_iterations,
                  "Major_feasibility_tolerance": settings.tolerance,
                  "Major_optimality_tolerance": settings.tolerance},
    }
    # Merge backend dictionaries so a print option does not erase the shared
    # feasibility/optimality budget. Do not mutate caller-owned settings.
    for key, value in settings.options.items():
        if key in options and isinstance(options[key], dict) and isinstance(value, dict):
            options[key] = {**options[key], **value}
        else:
            options[key] = value
    if 'qpsol' in options and (settings.backend not in SQP_QP or options['qpsol'] != SQP_QP[settings.backend]):
        raise ValueError('QP plugin must match the chosen SQP backend')
    opti.solver('sqpmethod' if settings.backend in SQP_QP else settings.backend, options)
    try:
        solution = opti.solve()
    except RuntimeError as error:
        try:
            status = opti.stats().get("return_status", "unknown")
        except RuntimeError:
            status = ('QP subproblem rejected' if 'conic process failed' in str(error).lower()
                      else 'solver raised before returning a status')
        if settings.diagnostics_path is not None:
            import json
            from pathlib import Path
            path=Path(settings.diagnostics_path);path.parent.mkdir(parents=True,exist_ok=True)
            try:
                values=np.asarray(opti.debug.value(opti.g)).ravel();lower=np.asarray(opti.debug.value(opti.lbg)).ravel();upper=np.asarray(opti.debug.value(opti.ubg)).ravel();violation=np.maximum.reduce([lower-values,values-upper,np.zeros(len(values))]);indices=np.argsort(violation)[-20:][::-1]
                finite=lambda v:float(v) if np.isfinite(v) else None
                rows=[dict(index=int(i),violation=finite(violation[i]),value=finite(values[i]),lower=finite(lower[i]),upper=finite(upper[i]),source=opti.debug.g_describe(int(i))) for i in indices]
                path.write_text(json.dumps(dict(status=status,accepted=False,constraints=rows),indent=2)+'\n')
            except RuntimeError:path.write_text(json.dumps(dict(status=status,accepted=False,diagnostics='unavailable'))+'\n')
        raise NLPRejectedError(settings.backend, status) from error
    g = np.asarray(solution.value(opti.g)).reshape(-1)
    lo = np.asarray(solution.value(opti.lbg)).reshape(-1)
    hi = np.asarray(solution.value(opti.ubg)).reshape(-1)
    residual = float(max(np.max(lo-g, initial=0), np.max(g-hi, initial=0), 0))
    if (not np.isfinite(solution.value(opti.x)).all()
            or not np.isfinite(solution.value(opti.f))
            or np.isnan(lo).any() or np.isnan(hi).any() or not np.isfinite(g).all()):
        raise RuntimeError("nonfinite primal solution, objective or invalid constraint data")
    if residual > settings.acceptance_tolerance:
        raise RuntimeError(f"primal residual {residual:.3g} exceeds acceptance tolerance")
    return solution, residual
