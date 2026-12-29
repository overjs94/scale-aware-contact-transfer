"""Condense the same conic problem with NumPy or optional C++/Eigen products."""

import ctypes as ct
import os
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np


@lru_cache(maxsize=1)
def eigen_kernel():
    import casadi

    from .native_servo import _compile

    include = Path(os.environ.get("EIGEN3_INCLUDE_DIR", Path(casadi.__file__).parent / "include/eigen3"))
    with tempfile.TemporaryDirectory() as work:
        so = Path(work) / "allocation.so"
        _compile(
            [
                os.environ.get("CXX", "c++"),
                "-std=c++17",
                "-O3",
                "-DNDEBUG",
                "-shared",
                "-fPIC",
                "-I" + str(include),
                str(Path(__file__).with_name("allocation.cpp")),
                "-o",
                str(so),
            ]
        )
        fn = ct.CDLL(str(so)).ct_allocate
        fn.argtypes = [ct.c_int] * 4 + [ct.c_void_p] * 11
        fn.restype = None
        return fn


class AllocationMatrices:
    """The object dimension, actuator count and active set may change between calls."""

    def __init__(self, allocator, backend):
        if backend not in ("numpy", "eigen"):
            raise ValueError("Unsupported allocation kernel")
        self.kernel = eigen_kernel() if backend == "eigen" else None
        self.B = np.ascontiguousarray(allocator.B.toarray(), dtype=np.float64)
        self.P = np.ascontiguousarray(allocator.P.toarray(), dtype=np.float64)
        self.smooth = self.P + 2 * (self.B.T * allocator.weights) @ self.B
        self.weights = allocator.weights
        self.linear = allocator.L.toarray()
        self.soc = allocator.S.toarray()
        self.bounds = allocator.bounds
        self.constants = allocator.constants

    def condense(self, maps, torque_maps, planned, rhs, support, previous):
        A = np.ascontiguousarray(np.hstack(maps), dtype=float)
        T = np.ascontiguousarray(np.hstack(torque_maps), dtype=float)
        rhs = np.ascontiguousarray(rhs, dtype=float)
        w, n = self.B.shape
        d, m = len(rhs), len(T)
        target = self.weights * np.asarray(planned, dtype=float).ravel()
        P = self.P
        if support is not None:
            if np.shape(previous) != np.shape(planned) or not np.isfinite(previous).all():
                raise ValueError("Expected previous contact wrenches")
            P = self.smooth
            target += self.weights * np.asarray(previous, dtype=float).ravel()
            support = np.ascontiguousarray(support, dtype=float)
            if support.shape != (d,) or not np.isfinite(support).all() or np.min(support) < 0:
                raise ValueError("Invalid support weights")
        if A.shape != (d, w) or T.shape != (m, w) or rhs.shape != (d,) or target.shape != (w,):
            raise ValueError("Incompatible contact maps")
        if self.kernel is None:
            G = A @ self.B
            H = P.copy()
            q = -2 * self.B.T @ target
            if support is not None:
                scaled = 2 * G.T * support
                H += scaled @ G
                q -= scaled @ rhs
            return G, T @ self.B, H, q
        outputs = (np.empty((d, n)), np.empty((m, n)), np.empty((n, n)), np.empty(n))
        arrays = (self.B, A, T, P, target, support, rhs, *outputs)
        self.kernel(w, n, d, m, *(None if a is None else a.ctypes.data for a in arrays))
        return outputs

    def constraints(self, controlled, G, T, rhs, inactive, effort, bias):
        eq = [controlled @ G, *(self.B[6 * i : 6 * i + 6] for i in inactive)]
        A = np.vstack([*eq, self.linear, -T, T, self.soc])
        b = np.concatenate(
            [
                controlled @ rhs,
                np.zeros(6 * len(inactive)),
                self.bounds,
                effort - bias,
                effort + bias,
                self.constants,
            ]
        )
        return A, b, len(controlled) + 6 * len(inactive), len(self.bounds) + 2 * len(effort)
