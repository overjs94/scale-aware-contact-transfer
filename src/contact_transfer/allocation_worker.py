"""Deterministic two-rate experiments in simulation, including measured worker waits."""

from concurrent.futures import ThreadPoolExecutor
from copy import copy
from time import perf_counter_ns

import numpy as np

from .robot import Robot


def _private_robot(robot):
    """Pinocchio model gravity and data buffers are mutable, even for FK."""
    other = copy(robot)
    other.model = robot.model.copy()
    other.data = other.model.createData()
    return other


def _compute(job, q, v, ad, planned, active):
    job.solve_allocation(q, v, ad, planned, active)
    return job.allocation_logs[0], job.allocated, perf_counter_ns()


class AllocationWorker:
    """One outstanding request. Read only current, mode-compatible results.

    A fixed number of simulator ticks separates sampling and delivery. At the
    delivery tick the simulation waits for an unfinished job and records the
    wait. This makes the experiment repeatable, not a hardware scheduler.
    """

    def __init__(self, controller, lag_steps):
        c = controller
        task = c.problem.task_definition
        if (
            type(lag_steps) is not int
            or not 0 < lag_steps * c.dt < c.policy.allocation_dt_s
            or not c.policy.online_allocation
            or c.policy.allocation_profile != "compliant"
            or not isinstance(task.object, Robot)
            or not task.object.floating_base
            or task.object.n
        ):
            raise ValueError(
                "Require a rigid free body, compliant allocation and lag shorter than its period"
            )
        self.problem = copy(c.problem)
        self.problem.robots = tuple(_private_robot(r) for r in c.problem.robots)
        self.problem.task_definition = copy(task)
        self.problem.task_definition.object = _private_robot(task.object)
        self.lag_steps = lag_steps
        self.scope = None
        self.pending = None
        self.submitted = 0
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="wrench")

    def request(self, c, q, v, ad, planned, active):
        if self.pending is not None:
            raise RuntimeError("Overlapping allocation requests")
        # Only the worker touches the conic solver. No references to simulator
        # arrays or mutable estimator state are passed to the computation.
        job = copy(c)
        job.problem = self.problem
        job.allocation_logs = []
        job.disturbance = c.disturbance.copy()
        job.object_state = tuple(x.copy() for x in c.object_state)
        job.allocated = None if c.allocated is None else c.allocated.copy()
        self.due = round(c.t / c.dt) + self.lag_steps
        self.started = perf_counter_ns()
        self.pending = self.pool.submit(
            _compute, job, q.copy(), v.copy(), ad.copy(), planned.copy(), active
        )
        self.submitted += 1
        return planned if c.allocated is None else c.allocated

    def _finish(self, c, discard):
        start = perf_counter_ns()
        row, result, finished = self.pending.result()
        wait = perf_counter_ns() - start
        self.pending = None
        apply = discard is None and row["accepted"]
        if discard is None:
            # A rejected solution returns to the current plan immediately.
            c.allocated = result if apply else None
        row.update(
            applied=apply,
            discarded=discard,
            delivered_s=c.t if apply else None,
            worker_elapsed_ns=finished - self.started,
            wait_ns=wait,
            worker_late=finished - self.started > round(self.lag_steps * c.dt * 1e9),
        )
        c.allocation_logs.append(row)

    def poll(self, c, scope):
        if scope != self.scope:
            if self.pending is not None:
                self._finish(c, "scope_changed")
            c.allocated = None
            c.last_active = None
            self.scope = scope
        if self.pending is not None and round(c.t / c.dt) >= self.due:
            self._finish(c, None)

    def close(self, c):
        try:
            if self.pending is not None:
                self._finish(c, "execution_ended")
        finally:
            self.pool.shutdown(wait=True)

    def report(self, logs):
        if len(logs) != self.submitted:
            raise RuntimeError("Unaccounted allocation job")
        return dict(
            lag_steps=self.lag_steps,
            submitted=self.submitted,
            applied=sum(x["applied"] for x in logs),
            discarded=sum(x["discarded"] is not None for x in logs),
            rejected=sum(not x["accepted"] for x in logs),
            worker_late=sum(x["worker_late"] for x in logs),
            peak_wait_ms=max((x["wait_ns"] for x in logs), default=0) * 1e-6,
            median_worker_ms=float(np.median([x["worker_elapsed_ns"] for x in logs])) * 1e-6
            if logs
            else None,
            simulation_waits_at_delivery=True,
        )
