"""Paired source polytope ablation using fixed tool assignments and strict PMI."""

import argparse
from dataclasses import replace
from pathlib import Path
from time import process_time

import numpy as np
from benchmark_sequence import DEFAULT_ROOT
from export_full_recording import load_recorded_plan
from report_sequences import digest, read_json

from contact_transfer.full_pipeline import (
    polish_keyframe,
    scenario_solver_settings,
    support_contacts,
)
from contact_transfer.full_recording import (
    load_interval,
    load_key,
    save_key,
    write_json,
)
from contact_transfer.full_validation import (
    numeric_contact,
    support_patch_contains,
    validate_keyframe,
)


def environment(p, k):
    sys = p.system
    key = p.task_definition.keyframes[k]
    q = np.r_[np.zeros(sys.object_q.start), key["object_q"]]
    return tuple(
        c
        for c in support_contacts(p, key["phase"], 1)
        if abs(numeric_contact(p, c, q)[0]) <= 2.0e-5 and support_patch_contains(p, c, q)
    )


def prepare(root, task, mode, work):
    record = load_recorded_plan(DEFAULT_ROOT, task, model_directory=work / "models")
    p = record[0]
    p.source_robustness = mode == "on"
    cfg = p.task_definition.configuration
    # Both terms must remain defined when rho is disabled.
    p.task_definition.configuration = replace(cfg, source=replace(cfg.source, geometry_weight=1000.0))
    return record


def optimize_keys(root, task, mode):
    out = root / task / mode / "keys"
    out.mkdir(exist_ok=False, parents=True)
    p, original, *_ = prepare(root, task, mode, out)
    previous = None
    rows = []
    settings = scenario_solver_settings()
    for k, old in enumerate(original):
        begin = process_time()
        env = environment(p, k)
        key = p.keyframe(k, previous, environment=env, settings=settings)
        key = polish_keyframe(p, key, env)
        check = validate_keyframe(p, key, env)
        if not check["passed"]:
            raise RuntimeError(str(check))
        save_key(out / f"key{k}.npz", key, f"{task}/{mode}/{k}")
        rows.append(
            dict(
                key=k,
                cpu_s=process_time() - begin,
                rho=key.rho,
                source=key.source,
                validation=check,
                delta=np.max(abs(key.positions - old.positions)),
                file_sha256=digest(out / f"key{k}.npz"),
            )
        )
        write_json(out / "keys.json", rows)
        previous = key
        print(k, round(rows[-1]["cpu_s"], 2), key.rho, rows[-1]["delta"], flush=True)


def recorded(root, task, mode, work):
    keys = root / task / mode / "keys"
    rows = read_json(keys / "keys.json")
    p, original, _, _, _ = prepare(root, task, mode, work)
    if len(rows) != len(original):
        raise ValueError("Partial source transfer")
    fresh = []
    for k, row in enumerate(rows):
        f = keys / f"key{k}.npz"
        if row["file_sha256"] != digest(f):
            raise ValueError("Modified realization")
        key = load_key(f, f"{task}/{mode}/{k}")
        if not validate_keyframe(p, key, environment(p, k))["passed"]:
            raise ValueError("Unverified keyframe")
        if key.rho != row["rho"] or row["key"] != k:
            raise ValueError("Mismatch in archived frame radius or index")
        if key.source["source_robustness_enabled"] != (mode == "on"):
            raise ValueError("Wrong source objective")
        fresh.append(key)
    return reference_seeds(p, task, original, fresh)


def reference_seeds(p, task, original, fresh):
    """Shift a common motion reference to the specified pair of endpoints."""
    from contact_transfer.full_trajectory import interval_contacts

    # Use a single, unmodified reference solution for both backends and treatments.
    # Interpolate each endpoint displacement smoothly. Each solve is independent.
    folder = Path("docs/validation/pmi-strict/data") / task / "after/ci-ddp-merit"
    plan = read_json(folder / "planning.json")
    seeds, contacts = [], []
    for k, row in enumerate(plan["intervals"]):
        seed = load_interval(folder / f"interval{k}.npz", row["endpoints_sha256"])
        a, b = (fresh[j].q - original[j].q for j in (k, k + 1))
        s = np.linspace(0.0, 1.0, len(seed.q))
        w = s * s * (3.0 - 2 * s)
        seed.q += np.outer(1.0 - w, a) + np.outer(w, b)
        seed.q[[0, -1]] = np.stack([fresh[k].q, fresh[k + 1].q])
        cs = interval_contacts(p, k, fresh[k], len(seed.dt))
        # Initializer metadata only. Keep the original material coordinates
        # available when an attached gripper must balance a moved point tool.
        seed.reference_sites = {
            c.name: (c.point_object, c.basis())
            for c in interval_contacts(p, k, original[k], len(seed.dt))
            if c.robot_index is not None
        }
        seeds.append(seed)
        contacts.append(cs)
    return p, fresh, seeds, contacts, None


def plan_arm(root, task, mode, backend):
    from benchmark_sequence import parse_args, solve_intervals
    from benchmark_strict_pmi import sequence_args
    from collect_pmi_sequence import assemble

    folder = root / task / mode / backend
    trials = read_json(Path("docs/validation/pmi-strict/protocol.json"))[task]
    parts = []
    # Keep all tolerances and grids. Both backends receive the same external seed.
    data = recorded(root, task, mode, folder)
    for i, batch in enumerate(trials["batches"]):
        path = folder / f"batch{i}"
        opts = {k: v for k, v in batch.items() if k not in ("predictor", "predictor_iterations")}
        if not (path / "planning.json").exists():
            args = parse_args(sequence_args(task, backend, path, **opts))
            list(solve_intervals(args, recorded=data))
        summary = read_json(path / "planning.json")
        if (
            summary["task"] != task
            or summary["backend"] != backend
            or sorted(opts["indices"]) != sorted(r["index"] for r in summary["intervals"])
        ):
            raise ValueError("Stale or incomplete batch, use a fresh output directory")
        parts.append(path)
    if all(all(row["passed"] for row in read_json(d / "planning.json")["intervals"]) for d in parts):
        assemble(parts, folder / "final")


def control_variant(problem, point_control):
    """Override point feedback only, after verification of the planned keys."""
    if point_control is None:
        return
    seconds, gain = point_control
    if not np.isfinite([seconds, gain]).all() or min(seconds, gain) < 0:
        raise ValueError("Point filter time and proportional gain must be finite and nonnegative")
    task = problem.task_definition
    base = task.configuration
    if base.execution.control_mode != "hybrid_feedback" or not any(
        c.kind == "P" for c in problem.capabilities
    ):
        raise ValueError("A point contact with hybrid feedback is required")
    task.configuration = replace(
        base, execution=replace(base.execution, point_force_filter_s=seconds, force_k=gain)
    )


def allocation_variant(problem, allocation):
    """Select feedback on verified trajectories without modifying the plan or hardware limits."""
    if allocation is None:
        return
    task = problem.task_definition
    base = task.configuration
    policy = base.execution
    if policy.control_mode != "hybrid_feedback":
        raise ValueError("Online allocation requires hybrid feedback in this comparison")
    dt, tau, *reserve = allocation
    compliant = len(reserve) == 1 and isinstance(reserve[0], str)
    (fraction,) = [1.0] if compliant else reserve or [1.0]
    if not np.isfinite([dt, tau]).all() or dt < policy.physics_dt_s or tau <= 0:
        raise ValueError("Invalid allocation interval or observer time constant")
    task.configuration = replace(
        base,
        execution=replace(
            policy,
            online_allocation=True,
            allocation_dt_s=dt,
            disturbance_filter_s=tau,
            allocation_profile="compliant" if compliant else "tracking" if reserve else "knot",
            allocation_kernel=reserve[0] if compliant else "sparse",
            point_friction_fraction=fraction,
            allocation_grip_fraction=min(policy.jaw_force_fraction, policy.allocation_grip_fraction),
        ),
    )


def rollout(
    root, task, mode, backend, *, point_control=None, dwell_direction=(1.0, -2.0, 1.0), allocation=None
):
    from replay_sequence import replay

    def make_recorded(work):
        data = recorded(root, task, mode, work)
        control_variant(data[0], point_control)
        allocation_variant(data[0], allocation)
        return data

    folder = root / task / mode / backend
    radius = min(read_json(root / task / m / "keys/keys.json")[0]["rho"] for m in ("off", "on"))
    return replay(
        DEFAULT_ROOT,
        folder / "final",
        folder / "rollout",
        recorded_factory=make_recorded,
        torque_integration="pmi_root_eigen",
        release_duration_s=0.12,
        dwell_direction=dwell_direction,
        dwell_radius=radius,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("keys", "plan", "rollout"))
    parser.add_argument("root", type=Path)
    parser.add_argument("task", choices=("assembly", "box", "panel"))
    parser.add_argument("mode", choices=("on", "off"))
    parser.add_argument("backend", nargs="?", choices=("ci-ddp-merit", "ipopt"))
    args = parser.parse_args()
    case = (args.root, args.task, args.mode)
    if args.stage == "keys":
        optimize_keys(*case)
    elif args.backend is None:
        parser.error("Select an interval solver")
    elif args.stage == "plan":
        plan_arm(*case, args.backend)
    elif not rollout(*case, args.backend):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
