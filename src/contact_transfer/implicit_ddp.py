"""Experimental full-space constrained DDP for the contact-implicit transcription.

Each backward step eliminates (control, contact variables, next state)
subject to the implicit dynamics. An uncontrollable terminal condition is
propagated as an equality on the preceding state, not softened into a cost.
"""
from time import process_time

import casadi as ca
import numpy as np
from scipy import linalg, sparse


def _flat(a):
    return np.asarray(a, dtype=float).reshape(-1)


def _norm(a):
    return float(np.max(np.abs(a), initial=0))


def _updated_slacks(constraints, linear, narrow):
    # Near a boundary keep the fraction-to-boundary interior estimate.
    return np.where(constraints < (-1e-6 if narrow else -1e-10), -constraints, linear)


def _indices(var, x):
    row, col = ca.jacobian(ca.vec(var), x).sparsity().get_triplet()
    if not np.array_equal(np.sort(row), np.arange(var.numel())):
        raise ValueError('Expected independent state/control variables')
    return np.asarray(col, int)[np.argsort(row)].reshape(var.shape, order='F')


def stages(opti, Q, V, U, H, apertures, ends):
    x = opti.x
    states = np.vstack([_indices(Q, x), _indices(V, x),
                        *(_indices(a, x).T for a in apertures.values())]).T
    inputs = _indices(U, x).T
    if isinstance(H, ca.MX):
        inputs = np.column_stack((inputs, _indices(H, x)))
    start = max(states.max(), inputs.max(initial=-1)) + 1
    controls = []
    for u, end in zip(inputs, ends):
        controls.append(np.r_[u, np.arange(start, end, dtype=int)])
        start = end
    if not np.array_equal(np.sort(np.concatenate([*states, *controls])), np.arange(opti.nx)):
        raise ValueError('Unassigned stage decisions')
    return states, controls


def _partition(states, controls, jac, hess):
    # The earliest possible owner of a row is the latest first-use of any
    # participating column. Verify locality structurally, including curvature.
    first = np.empty(jac.shape[1], int)
    last = np.empty_like(first)
    for i, u in enumerate(controls):
        first[states[i+1]] = i
        last[states[i]] = i
        first[u] = last[u] = i
    first[states[0]] = 0
    last[states[-1]] = len(controls)-1
    row, col = jac.sparsity().get_triplet()
    owner = np.zeros(jac.shape[0], int)
    np.maximum.at(owner, row, first[col])
    a, b = hess.sparsity().get_triplet()
    if np.any(last[col] < owner[row]) or np.any(last[a] < first[b]):
        raise ValueError('Nonlocal constraints or cost require an augmented state')
    return owner


def backward_forward(states, controls, rows, W, gradient, E, defect, *, start=0, reg=0.):
    """Solve the equality-constrained Bellman recursion and recover duals."""
    policies = []
    ns = states.shape[1]
    value = np.zeros((ns, ns))
    linear = np.zeros(ns)
    tail = np.zeros((0, ns))
    error = np.empty(0)
    for i in reversed(range(start, len(controls))):
        # At the root the initial state is an equality-constrained decision.
        nx = ns if i > start else 0
        idx = np.r_[states[i], controls[i], states[i+1]]
        nw = len(idx)-nx
        H = W[idx][:, idx].toarray()
        h = gradient[idx].copy()
        # State diagonal/gradient belongs to the step on its left.
        H[:nx, :nx] = 0.
        h[:nx] = 0.
        H[-ns:, -ns:] += value
        h[-ns:] += linear
        H[nx:, nx:] += reg*np.eye(nw)
        r = rows[i]
        A = np.zeros((len(r)+len(tail), len(idx)))
        A[:len(r)] = E[r][:, idx].toarray()
        A[len(r):, -ns:] = tail
        b = np.r_[defect[r], error]
        # E_w w = -[b E_x] [1;x].  Left-null components constrain x.
        left, sig, right = linalg.svd(A[:, nx:], full_matrices=True, check_finite=False)
        rank = int(np.sum(sig > max(1., sig[0] if len(sig) else 0.)*1e-10))
        inverse = (right[:rank].T/sig[:rank]) @ left[:, :rank].T
        null, carry = right[rank:].T, left[:, rank:]
        rhs = np.column_stack([b, A[:, :nx]])
        error, tail = carry.T @ b, carry.T @ A[:, :nx]
        if not nx and _norm(error) > 1e-7:
            raise RuntimeError(f'Inconsistent linearized endpoint ({_norm(error):.3g})')
        policy = -inverse @ rhs
        Hww = H[nx:, nx:]
        d = np.column_stack([h[nx:], H[nx:, :nx]])
        if null.shape[1]:
            reduced = null.T @ Hww @ null
            factor = linalg.cho_factor((reduced+reduced.T)*.5, check_finite=False)
            policy -= null @ linalg.cho_solve(factor, null.T @ (d+Hww @ policy),
                                             check_finite=False)
        dual = -inverse.T @ (d+Hww @ policy)
        # Substitute the affine policy, retaining the constrained value
        # function on the null space of the propagated equalities.
        P = np.vstack((np.eye(nx), policy[:, 1:]))
        value = P.T @ H @ P
        value = .5*(value+value.T)
        linear = P.T @ (h+H[:, nx:] @ policy[:, 0])
        policies.append((idx, nx, r, policy, dual, carry))

    step = np.zeros_like(gradient)
    dy = np.zeros_like(defect)
    multiplier = np.zeros(len(error))
    for idx, nx, r, policy, dual, carry in reversed(policies):
        state = np.r_[1., step[idx[:nx]]]
        step[idx[nx:]] = policy @ state
        y = dual @ state + carry @ multiplier
        dy[r], multiplier = y[:len(r)], y[len(r):]
    return step, dy


class _Solution:
    def __init__(self, opti, x, iteration):
        self.opti, self.x, self.iteration = opti, x, iteration
        self.params = opti.value(opti.p)
        self.cache = {}

    def stats(self):
        return dict(iter_count=self.iteration)

    def value(self, expr):
        if not isinstance(expr, ca.MX):
            return np.asarray(expr)
        if id(expr) in self.cache:
            return self.cache[id(expr)][1]
        fn = ca.Function('readout', [self.opti.x, self.opti.p], [expr])
        return np.asarray(fn(self.x, self.params)).squeeze()

    def prepare(self, expressions):
        # Evaluate shared FK, Jacobian and contact subgraphs only once.
        # Keep the actual MX object alive for the lifetime of its cache key.
        items = [e for e in expressions if isinstance(e,ca.MX)]
        if items:
            fn = ca.Function('readout', [self.opti.x, self.opti.p], items)
            values = fn.call([ca.DM(self.x),ca.DM(self.params)])
            self.cache = {id(e):(e,np.asarray(v).squeeze()) for e,v in zip(items,values)}


class DDPLineSearchError(RuntimeError):
    """A finite Newton direction failed the merit decrease test."""


class ImplicitDDP:
    """Interior-point constrained multiple-shooting DDP. No NLP fallback."""
    backend_name = 'ci-ddp'
    kkt_recovery = False
    consistent_slack_merit = False
    initial_barrier = 1e-5
    narrow_barrier_floor = 1e-10
    direction = staticmethod(backward_forward)
    def __init__(self, *, verbose=False, feedback_filter=False, batch_readout=False,
                 common_subexpressions=False, expand_graph=False, reuse_curvature=False, cost_curvature=False):
        self.cost_curvature = cost_curvature
        if sum([common_subexpressions,expand_graph,reuse_curvature,cost_curvature])>1:
            raise ValueError('Choose a single derivative strategy')
        if cost_curvature:
            self.backend_name = "ci-ddp-cost"
        self.reuse_curvature = reuse_curvature
        if reuse_curvature:
            self.backend_name = "ci-ddp-refresh"
        self.expand_graph = expand_graph
        if expand_graph:
            self.backend_name = 'ci-ddp-sx'
        self.common_subexpressions = common_subexpressions
        if common_subexpressions:
            self.backend_name = 'ci-ddp-cse'
        self.verbose = verbose
        self.feedback_filter = feedback_filter
        self.batch_readout = batch_readout
        self.history = []
        self.phase_cpu_s = dict(jacobian=0., hessian=0., direction=0., line_search=0.)

    def __call__(self, opti, Q, V, U, H, apertures, impulses, ends, settings, *, initial_dual=None):
        self.states, self.controls = stages(opti, Q, V, U, H, apertures, ends)
        self.opti = opti
        self.settings = settings
        x = opti.x
        f, g = ca.substitute([opti.f, opti.g], [opti.p], [ca.DM(opti.value(opti.p))])
        if self.common_subexpressions:
            # Share repeated FK, dynamics and contact evaluations before AD.
            # Neither variables nor residual rows are re-ordered or condensed.
            f, g = ca.cse([f, g])
        lam = ca.MX.sym('lam', opti.ng)
        if settings.interval_derivatives != 'global':
            # Same physical coordinates and multiplier order as the full NLP.
            # The backward sweep uses both triangles of the Lagrangian Hessian.
            p = ca.DM(opti.value(opti.p))
            _, J = settings.options['jac_g'](x, p)
            Hess = ca.triu2symm(settings.options['hess_lag'](x, p, 1., lam))
        else:
            J = ca.jacobian(g, x)
            # Optional SQP approximation. Omit the constraint second derivatives
            # only in the direction solve. The model, Jacobian, barrier and true
            # KKT tests below still include every equality and inequality.
            Hess = ca.hessian(f if self.cost_curvature else f+ca.dot(lam, g), x)[0]
        self.owner = _partition(self.states, self.controls, J, Hess)
        self.eval = ca.Function('cost_constraints', [x], [f, g])
        self.deriv = ca.Function('first', [x], [ca.gradient(f, x), J])
        self.hessian = ca.Function('second', [x, lam], [Hess])
        if self.expand_graph:
            self.eval = self.eval.expand()
            self.deriv = self.deriv.expand()
            self.hessian = self.hessian.expand()
        self.lo, self.hi = (_flat(opti.value(v)) for v in (opti.lbg, opti.ubg))
        self.seed = _flat(opti.debug.value(x, opti.initial()))
        self.x = self.seed.copy()
        self.fields = Q, V, U, H, apertures, impulses
        return self.solve(initial_dual=initial_dual)

    def solve(self, start=0, measurement=None, *, initial_dual=None):
        started = process_time()
        x = self.x.copy()
        lo, hi = self.lo, self.hi
        live = self.owner >= start
        fixed = np.empty(0, dtype=int)
        active = np.ones(len(x), bool)
        durations = (_indices(self.fields[3], self.opti.x).ravel()
                     if isinstance(self.fields[3], ca.MX) else np.empty(0, int))
        if not start and measurement is not None:
            raise ValueError('The initial state is fixed by the first keyframe')
        if start:
            if not 0 < start < len(self.controls) or measurement is None:
                raise ValueError('A measured interior state is required')
            measured = _flat(measurement)
            count = self.fields[0].shape[0]+self.fields[1].shape[0]
            if len(measured) != count or not np.isfinite(measured).all():
                raise ValueError('Invalid measured q,v')
            for i in range(start):
                active[self.states[i]] = active[self.controls[i]] = False
            x[self.states[start, :count]] = measured
            # The low-level servo has already been given a clock. Fix the
            # originally optimized times on subsequent feedback solves.
            fixed = np.r_[self.states[start], durations[start:]]
        target = x[fixed].copy()
        fixed_jac = sparse.eye(len(x), format='csr')[fixed]
        eq = np.flatnonzero(live & (lo == hi))
        up = np.flatnonzero(live & np.isfinite(hi) & (lo != hi))
        low = np.flatnonzero(live & np.isfinite(lo) & (lo != hi))
        bounds = np.r_[up, low]
        signs = np.r_[np.ones(len(up)), -np.ones(len(low))]
        bound = np.r_[hi[up], -lo[low]]
        owners = self.owner[eq]
        if start:
            owners = np.r_[owners, np.full(self.states.shape[1], start), np.arange(start,len(durations))]
        rows = [np.flatnonzero(owners == i) for i in range(len(self.controls))]

        def evaluate(point):
            f, g = self.eval(point)
            g = _flat(g)
            return float(f), np.r_[g[eq]-lo[eq], point[fixed]-target], signs*g[bounds]-bound

        f, e, c = evaluate(x)
        s = np.maximum(-c, 1e-7)
        mu = self.initial_barrier
        # In a two-sided band narrower than the initial interior push,
        # the two positive slack estimates cannot be jointly feasible.
        # Track primal and dual fractions separately until the central
        # path fits inside the band.
        narrow = bool(np.any(live & (lo < hi) & (hi-lo < 2e-7)))
        restorative = start > 0 and self.feedback_filter
        if restorative:
            # Keep the previous barrier scale on a measured warm start.
            # Resetting it on a near-active, now fixed, time bound creates
            # an artificially large opposing multiplier.
            mu = max(1e-10, min(mu, self.history[-1]['mu']))
        z = mu/s
        # Positive duration cost would produce a huge unconstrained Newton
        # step on an initially flat time variable. Balance its gradient with
        # the multiplier on the lower time bound, keeping the primal seed.
        stamp = process_time()
        gf, J0 = self.deriv(x)
        initial_jacobian = J0.sparse().tocsc()
        self.phase_cpu_s['jacobian'] += process_time()-stamp
        for d in (() if start else durations):
            indices = initial_jacobian[:, d].nonzero()[0]
            location = np.flatnonzero(np.isin(low, indices) & np.isfinite(hi[low]))
            if len(location) == 1:
                z[len(up)+location[0]] = max(.01, float(gf[d]))
        y = np.zeros(len(e))
        if initial_dual is not None:
            # Opti stores one signed multiplier per row. CI-DDP uses
            # nonnegative multipliers for both faces of a two-sided band.
            # Push the inactive face into the interior without reusing
            # the cold-start time multiplier or a previous feedback solve.
            lam0 = _flat(initial_dual)
            if start or lam0.shape != lo.shape or not np.isfinite(lam0).all():
                raise ValueError('Expected finite signed multipliers for the full horizon')
            y = lam0[eq].copy()
            mu = 1e-9
            s = np.maximum(-c, 1e-10)
            z = np.maximum(signs*lam0[bounds], np.minimum(mu/s, 1e-6))
        reg = 0.
        acceptable = 0
        previous = np.inf
        curvature = None
        age = 0
        for it in range(self.settings.max_iterations+1):
            if it == 0:
                grad, J = gf, initial_jacobian.tocsr()
            else:
                stamp = process_time()
                grad, J = self.deriv(x)
                J = J.sparse().tocsr()
                self.phase_cpu_s['jacobian'] += process_time()-stamp
            E = sparse.vstack([J[eq], fixed_jac], format='csr')
            A = J[bounds].multiply(signs[:, None]).tocsr()
            lam = np.zeros(len(self.lo))
            lam[eq] = y[:len(eq)]
            np.add.at(lam, bounds, signs*z)
            dual = _flat(grad)+J.T @ lam
            dual[fixed] += y[len(eq):]
            dual[~active] = 0.
            rp = c+s
            primal = max(_norm(e), float(c.max(initial=0)))
            complementarity = _norm(s*z)
            entry = dict(it=it, cost=f, primal=primal, slack=_norm(rp),
                         dual=_norm(dual), complementarity=complementarity, mu=mu)
            self.history.append(entry)
            if self.verbose:
                print(it, ' '.join(f'{v:.4g}' for v in list(entry.values())[1:]), flush=True)
            if not np.isfinite(list(entry.values())).all():
                raise RuntimeError('Nonfinite DDP iterate')
            strict = max(primal, _norm(rp), _norm(dual), complementarity) <= self.settings.tolerance
            # Optional IPOPT-like acceptable profile. Always enforce the
            # same unscaled primal test and independent contact gates.
            options = self.settings.options
            ok = (max(primal,_norm(rp)) <= self.settings.tolerance
                  and max(_norm(dual),complementarity) <= options.get('ipopt.acceptable_tol',0.)
                  and abs(f-previous) <= options.get('ipopt.acceptable_obj_change_tol',0.))
            acceptable = acceptable+1 if ok else 0
            previous = f
            if strict or 0 < options.get('ipopt.acceptable_iter',0) <= acceptable:
                entry['stop'] = 'strict' if strict else 'acceptable'
                self.x = x
                self.multipliers = lam
                return _Solution(self.opti, x, it), primal
            if process_time()-started > self.settings.options.get('ipopt.max_cpu_time', 180.):
                raise RuntimeError('DDP CPU budget exhausted')
            if it == self.settings.max_iterations:
                break
            # Modified Newton: lag only the smooth Lagrangian curvature.
            # Always refresh the first derivatives, feasibility, linearized
            # contact constraints, barrier curvature and acceptance tests.
            refresh = (not self.reuse_curvature or it<2 or age>=3 or
                       self.history[-2]['alpha']<.1 or self.history[-2]['mu']!=mu or
                       _norm(dual)>1.15*self.history[-2]['dual'])
            if refresh:
                stamp = process_time()
                curvature = self.hessian(x, lam).sparse()
                self.phase_cpu_s['hessian'] += process_time()-stamp
                age = 0
            if self.reuse_curvature:
                entry['curvature_age'] = age
            age += 1
            W = curvature + A.T @ A.multiply((z/s)[:, None])
            W = W.tocsr()
            rc = z*s-mu
            gradient = dual + A.T @ ((z*rp-rc)/s)
            stamp = process_time()
            while True:
                try:
                    step, dy = self.direction(self.states, self.controls, rows, W, gradient,
                                                E, e, start=start, reg=reg)
                    break
                except np.linalg.LinAlgError:
                    reg = max(1e-9, reg*10)
                    if reg > 1e6:
                        raise RuntimeError('DDP curvature correction failed')
            self.phase_cpu_s['direction'] += process_time()-stamp
            # The clock and measured restart state are hard equalities. Even
            # tiny proximal steps in these coordinates can upset the merit
            # test near active lower bounds. Keep them exact at every trial.
            step[fixed] = target-x[fixed]
            ds = -rp-A @ step
            dz = -(rc+z*ds)/s
            alpha = 1/max(1., -np.min(ds/s, initial=0)/.995)
            fraction = alpha
            beta = 1/max(1., -np.min(dz/z, initial=0)/.995)
            penalty = max(1., 1.1*_norm(y+dy), 1.1*_norm(z+dz))
            feas = np.abs(e).sum()+np.abs(rp).sum()
            slope = float(_flat(grad) @ step - mu*(ds/s).sum()-penalty*feas)
            stamp = process_time()
            for _ in range(24):
                trial = x+alpha*step
                st = s+alpha*ds
                ft, et, ct = evaluate(trial)
                # Score the same positive slacks that will actually be
                # installed. Otherwise a feasible inactive inequality can
                # incur a large L1 penalty for a discarded linearized slack.
                if self.consistent_slack_merit:
                    st = _updated_slacks(ct, st, narrow)
                violation = np.abs(et).sum()+np.abs(ct+st).sum()
                merit = ft-f-mu*np.log(st/s).sum()+penalty*(violation-feas)
                # A sensor update can be far from the previous trajectory.
                # Far from feasibility, allow an infeasibility-reducing
                # step even when it increases nominal tracking cost.
                improves = (restorative and primal > 1e-6 and
                            max(_norm(et),ct.max(initial=0)) < (1.-.1*alpha)*primal)
                if (improves or merit <= 1e-4*alpha*min(slope, 0.)+1e-12 or
                        (ft < f - 1e-6*alpha and max(_norm(et), ct.max(initial=0)) < 10.)):
                    break
                alpha *= .5
            else:
                # Near feasibility, the L1 merit can reject useful multiplier
                # corrections. Try the same direction with a KKT residual test.
                # Require feasibility before AND after, with no new tolerance.
                tol = self.settings.tolerance
                if not self.kkt_recovery or max(primal,_norm(rp)) > tol:
                    raise DDPLineSearchError('DDP line search failed')
                alpha = min(fraction,beta)
                for _ in range(12):
                    trial, st = x+alpha*step, s+alpha*ds
                    ft, et, ct = evaluate(trial)
                    st = _updated_slacks(ct, st, narrow)
                    if (np.isfinite(ft) and _norm(et) <= tol and _norm(ct+st) <= tol
                            and ct.max(initial=0) <= tol and np.all(st > 0)):
                        zt = z+alpha*dz
                        yt = y+alpha*dy
                        lt = np.zeros_like(lam)
                        lt[eq] = yt[:len(eq)]
                        np.add.at(lt,bounds,signs*zt)
                        gt, jt = self.deriv(trial)
                        dt = _flat(gt)+jt.sparse().T @ lt
                        dt[fixed] += yt[len(eq):]
                        dt[~active] = 0.
                        if (np.all(zt > 0) and _norm(dt) <= (1.-.1*alpha)*_norm(dual)
                                and _norm(st*zt) <= max(tol,complementarity)):
                            beta = alpha
                            entry['kkt_recovery'] = True
                            break
                    alpha *= .5
                else:
                    raise DDPLineSearchError('DDP line search failed')
            self.phase_cpu_s['line_search'] += process_time()-stamp
            entry.update(alpha=alpha, beta=beta, reg=reg)
            x, f, e, c, s = trial, ft, et, ct, st
            s = _updated_slacks(c, s, narrow)
            z += (beta if narrow else min(2*alpha,beta))*dz
            y += alpha*dy
            reg = reg*.25 if reg > 1e-10 else 0.
            # A narrow two-sided band can stall the current barrier path.
            # Permit its reduction on a nearly feasible short step. This
            # changes only the search direction, never the stopping gates.
            if (max(primal, complementarity) <= max(10*mu, 1e-6)
                    and (narrow or _norm(dual) <= max(10*mu, 1e-6) or alpha < .005)):
                mu = max(self.narrow_barrier_floor if narrow else 1e-9, .1*mu)
        raise RuntimeError('DDP iteration budget exhausted')
