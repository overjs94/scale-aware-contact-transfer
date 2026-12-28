"""Measure serial controller callbacks in a repeat of the audited panel dwell."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns, thread_time_ns

import numpy as np
from benchmark_dwell_response import load_episode
from benchmark_source_transfer import allocation_variant
from replay_sequence import dwell_pulses
from report_sequences import digest, read_json

from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_execution import native_controller_scene
from contact_transfer.full_recording import write_json
from contact_transfer.full_scene import build_scene
from contact_transfer.perturbations import WrenchSchedule


def stats(timing, period):
    values = np.asarray(timing, float) * 1e-6
    if not len(values) or not np.isfinite(values).all() or np.min(values) < 0:
        raise ValueError("Missing or negative samples")
    return dict(
        samples=len(values),
        budget_ms=period,
        mean_ms=float(np.mean(values)),
        median_ms=float(np.median(values)),
        p95_ms=float(np.percentile(values, 95)),
        p99_ms=float(np.percentile(values, 99)),
        max_ms=float(np.max(values)),
        over_budget=int(sum(values > period)),
    )


class TimedLoop:
    """Exclude MuJoCo physics, simulator-side trace capture and compilation."""

    def __init__(self, controller):
        self.controller = controller
        self.samples = []
        self.stages = []
        self.reference = self.timed(controller.reference)
        self.observe = self.timed(controller.observe)

    def timed(self, func):
        def call(*args):
            wall = perf_counter_ns()
            cpu = thread_time_ns()
            out = func(*args)
            self.stages.append([perf_counter_ns() - wall, thread_time_ns() - cpu])
            return out

        return call

    def command(self, *args):
        n = len(self.controller.allocation_logs)
        out = self.timed(self.controller.command)(*args)
        if len(self.stages) != 3:
            raise ValueError("Incomplete controller cycle")
        self.samples.append((self.controller.t, len(self.controller.allocation_logs) > n, self.stages))
        self.stages = []
        return out


def probe(root):
    folder = root / "panel/off/ipopt"
    rollout = folder / "rollout"
    audit = read_json(rollout / "audit.json")
    path = rollout / "native/execution.npz"
    if digest(path) != audit["execution_sha256"]:
        raise ValueError("Unmatched reference rollout")
    reference = ExecutionTrace.load(path)
    with TemporaryDirectory() as tmp:
        ep, _ = load_episode(root, "panel", "off", folder / "final", Path(tmp) / "build")
        allocation_variant(ep.problem, (0.01, 0.03, "eigen"))
        scene = build_scene(ep.problem, Path(tmp) / "scene.xml", timestep=0.001, contacts_enabled=True)
        c, sim, _ = native_controller_scene(ep, scene)
        case, plan = ep.identity()
        schedule = WrenchSchedule(
            dwell_pulses(ep, audit["dwell"]["direction"], radius=audit["dwell"]["common_radius"])
        )
        loop = TimedLoop(c)
        trace = sim.run(
            loop,
            loop.reference,
            3.75,
            initial_q=c.reference(0)[0],
            case_id=case,
            plan_id=plan,
            external_forces=schedule,
        )
    if (
        trace.metadata["plan_id"] != audit["plan_id"]
        or trace.metadata["compiled_model_sha256"] != reference.metadata["compiled_model_sha256"]
    ):
        raise ValueError("Repeated timing run used a different plan or model")
    for name in ("time", "q", "torque", "object_pose"):
        array = getattr(trace, name)
        if not np.array_equal(array, getattr(reference, name)[: len(array)]):
            raise ValueError(f"Timing run diverged in {name}")
    active = [sample for sample in loop.samples if sample[0] >= ep.preparation]
    service = np.array([s[2] for s in active])
    solves = np.array([s[1] for s in active])
    if len(active) != 1750 or sum(solves) != 175:
        raise ValueError("Invalid controller clock")
    result = {}
    for j, clock in enumerate(["wall", "thread_cpu"]):
        phases = service[:, :, j]
        total = np.sum(phases, axis=1)
        result[clock] = dict(
            all=stats(total, 1.0),
            without_solve=stats(total[~solves], 1.0),
            with_solve=stats(total[solves], 1.0),
            reference=stats(phases[:, 0], 1.0),
            observation=stats(phases[:, 1], 1.0),
            command=stats(phases[:, 2], 1.0),
        )
    return dict(
        plan_id=plan,
        execution_sha256=audit["execution_sha256"],
        matching_prefix_s=3.75,
        start_s=ep.preparation,
        allocation_attempts=len(c.allocation_logs),
        callbacks=result,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    write_json(args.output, probe(args.root))
