"""Scoped reuse of CasADi stage functions across separately transcribed NLPs."""
from collections import OrderedDict
from contextlib import contextmanager
from contextvars import ContextVar
from hashlib import sha256
from os import getpid
from threading import get_ident
from time import process_time

import casadi as ca


_active = ContextVar('contact_transfer_derivative_cache', default=None)


class _Cache:
    def __init__(self, capacity):
        self.capacity = capacity
        self._owner = getpid(), get_ident()
        self._entries = OrderedDict()
        self.hits = self.misses = self.bypasses = self.evictions = 0

    @property
    def size(self):
        return len(self._entries)

    def clear(self):
        """Drop all functions, preserving lifetime counters."""
        self._entries.clear()


@contextmanager
def derivative_cache(capacity=1):
    """Reuse exact stagewise/implicit-sx Jacobian and Hessian graphs in this scope.

    Capacity counts NLPs, not cells. Zero temporarily disables reuse. Each
    nested scope is independent. No solver, numeric solution, active set,
    parameter value or initial guess is cached. Use a separate scope per worker.
    """
    if type(capacity) is not int or capacity < 0:
        raise ValueError('Derivative cache capacity must be a nonnegative integer')
    cache = _Cache(capacity)
    token = _active.set(cache if capacity else None)
    try:
        yield cache
    finally:
        _active.reset(token)
        cache.clear()
        cache._owner = None


def _signature(opti, kernel, calls, mode):
    """Hash the actual graphs, including constants, sparsity and row ordering."""
    x, p = opti.x, opti.p
    # A fresh Opti renumbers all primitives. Rename only its inputs in the
    # exact order expected by jac_g and hess_lag. Keep the bounds, charts,
    # individual kernel inputs and outputs, even if absent from f or g.
    canonical = [ca.MX.sym('x', x.sparsity()), ca.MX.sym('p', p.sparsity())]
    exprs = [opti.f, opti.g, opti.lbg, opti.ubg]
    for inputs, outputs in calls:
        exprs.extend(inputs)
        exprs.extend(outputs)
    graph = ca.Function('stage_signature', canonical, ca.substitute(exprs, [x, p], canonical))
    # Opaque external code can change behavior without changing its name.
    if any(f.class_name() not in ('MXFunction', 'SXFunction', 'Newton')
           for f in graph.find_functions(-1)):
        return None
    digest = sha256()
    for part in (mode, str(ca.GlobalOptions.getMaxNumDir()), kernel.serialize(), graph.serialize()):
        data = part.encode('ascii')
        digest.update(len(data).to_bytes(8, 'little'))
        digest.update(data)
    return digest.hexdigest()


def interval_derivatives(opti, kernel, calls, *, implicit_system=None, timings=None):
    from .stage_derivatives import stage_derivatives

    cache = _active.get()
    key = None
    status = 'disabled'
    lookup = 0.
    if cache is not None and cache._owner == (getpid(), get_ident()):
        start = process_time()
        try:
            key = _signature(opti, kernel, calls, 'implicit-sx' if implicit_system else 'stagewise')
        except RuntimeError:
            # An unserializable CasADi graph must still be differentiated
            # normally. Never fall back to matching by dimensions or model name.
            key = None
        if key is None:
            cache.bypasses += 1
            status = 'bypass'
        elif key in cache._entries:
            cache._entries.move_to_end(key)
            cache.hits += 1
            status = 'hit'
        else:
            cache.misses += 1
            status = 'miss'
        lookup = process_time() - start

    build = 0.
    if status == 'hit':
        functions = cache._entries[key]
    else:
        start = process_time()
        functions = stage_derivatives(opti.x, opti.p, opti.f, opti.g, kernel, calls,
                                      implicit_system=implicit_system)
        build = process_time() - start
        if status == 'miss':
            # Publish only a complete pair. Returning a copy also protects
            # the entry from backend-specific options added by the caller.
            if len(cache._entries) == cache.capacity:
                cache._entries.popitem(last=False)
                cache.evictions += 1
            cache._entries[key] = functions
    if timings is not None:
        timings.update(derivative_cache=status, derivative_key=key,
                       derivative_lookup_cpu_s=lookup, derivative_build_cpu_s=build)
    return functions.copy()
