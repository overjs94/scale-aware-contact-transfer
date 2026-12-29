"""Pair identical logged panel wrench requests across conic assembly kernels."""

import argparse
from pathlib import Path
from time import perf_counter_ns, thread_time_ns

import numpy as np
from measure_pmi_pulse import reconstruct
from report_sequences import digest, read_json

from contact_transfer.allocation_reference import measured_support
from contact_transfer.full_recording import write_json
from contact_transfer.full_validation import numeric_contact
from contact_transfer.online_wrench import WrenchAllocator
from contact_transfer.trajectory import Contact


def inputs(ep, trace, rows, stride):
    """Freeze measured joint positions and use static robot bias for the timing comparison."""
    p = ep.problem
    sys = p.system
    obj = p.task_definition.object
    if obj.nv != 6 or any(c.kind != "P" for c in p.hardware_capabilities):
        raise ValueError("Expected a single rigid point-tool episode")
    length = p.task_definition.configuration.target.characteristic_length_m
    for index in range(0, len(rows), stride):
        r = rows[index]
        t = r["time"]
        step = int(round(t / trace.metadata["timestep"]))
        i = ep.phase(t)[0]
        key = ep.keyframes[i]
        q = np.r_[trace.q[step], trace.object_pose[step, 0]]
        if q.shape != key.q.shape or abs(t - trace.time[step]) > 1.0e-8:
            raise ValueError("Mismatched robot coordinates or sample")
        maps = []
        tmaps = []
        for j, (f, frame, cap, pt, R) in enumerate(
            zip(
                p.task_definition.features,
                p.frames,
                p.capabilities,
                key.positions,
                key.rotations,
                strict=True,
            )
        ):
            c = Contact(
                f.id, pt, R[:, 2], cap, robot_index=j, frame=frame, object_frame=f.frame, rotation_object=R
            )
            _, J, _, _ = numeric_contact(p, c, q)
            X = np.c_[np.zeros((sys.nv, 3)), J.T]
            maps.append(-X[sys.object_v])
            tmaps.append(np.asarray(sys.B).T @ X)
        bias = np.concatenate(
            [robot.gravity(q[qs]) for robot, qs in zip(p.robots, sys.q_slices, strict=True)]
        )
        planned = ep.reactions(t)
        args = (maps, np.asarray(r["rhs"]), planned, tmaps, bias, sys.effort, r["active"])
        previous = np.array(rows[index - 1]["reactions"]) if index else planned
        support = measured_support(obj, np.asarray(r["measured_environment"]), length)
        yield args, dict(previous=previous, support=support)


def compare(allocators, batch, rounds):
    if rounds < 1 or not batch:
        raise ValueError("Expected a nonempty timed batch")
    names = list(allocators)
    for a in allocators.values():
        a.solve(*batch[0][0], **batch[0][1])
    records = {k: [] for k in names}
    worst = 0.0
    for iteration in range(rounds):
        for j, (args, kw) in enumerate(batch):
            answers = {}
            shift = (j + iteration) % len(names)
            for name in names[shift:] + names[:shift]:
                f = allocators[name].solve
                wall = perf_counter_ns()
                cpu = thread_time_ns()
                out = f(*args, **kw)
                elapsed = thread_time_ns() - cpu
                duration = perf_counter_ns() - wall
                records[name].append((elapsed * 1e-6, duration * 1e-6, int(out["accepted"])))
                answers[name] = out
            ref = answers[names[0]]
            for answer in answers.values():
                if answer["accepted"] != ref["accepted"]:
                    raise ValueError("Different acceptance on identical SOCP")
                if ref["accepted"]:
                    worst = max(worst, float(np.max(abs(ref["reactions"] - answer["reactions"]))))
    stats = {}
    for name, values in records.items():
        cpu, wall, passed = np.asarray(values).T
        stats[name] = dict(
            calls=len(wall),
            accepted=int(sum(passed)),
            mean_cpu_ms=float(cpu.mean()),
            cpu_ms_p50_p95_p99=np.percentile(cpu, [50, 95, 99]).tolist(),
            wall_ms_p50_p95_p99=np.percentile(wall, [50, 95, 99]).tolist(),
            over_1ms=int(sum(wall > 1.0)),
            over_10ms=int(sum(wall > 10.0)),
        )
    return dict(kernels=stats, maximum_accepted_component_difference=worst)


def run(rollout, stride, rounds):
    ep, trace, _, _ = reconstruct(rollout)
    p = ep.problem
    audit = read_json(rollout / "audit.json")
    path = rollout / "native/allocation.json"
    if digest(path) != audit["allocation"]["log_sha256"] or stride < 1:
        raise ValueError("Unmatched allocation log or invalid stride")
    rows = read_json(path)
    variants = {
        k: WrenchAllocator(
            p.hardware_capabilities,
            kernel=k,
            project_unactuated=True,
            settings=p.conic_settings,
            characteristic_length=p.task_definition.configuration.target.characteristic_length_m,
        )
        for k in ("sparse", "numpy", "eigen")
    }
    batch = list(inputs(ep, trace, rows, stride))
    hard = [(a, {}) for a, kw in batch]
    return dict(
        plan_id=audit["plan_id"],
        allocation_sha256=digest(path),
        stride=stride,
        rounds=rounds,
        nominal_static_robot_bias=True,
        measured_support_cases=sum(kw["support"] is not None for _, kw in batch),
        hard=compare(variants, hard, rounds),
        compliant=compare({k: variants[k] for k in ("numpy", "eigen")}, batch, rounds),
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("rollout", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--stride", type=int, default=5)
    cli.add_argument("--rounds", type=int, default=3)
    args = cli.parse_args()
    write_json(args.output, run(args.rollout, args.stride, args.rounds))
