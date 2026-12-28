"""Rescore fresh-key PMI sequences, keeping planning failures in the denominator."""

import argparse
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from benchmark_source_transfer import allocation_variant, control_variant, recorded
from replay_sequence import check_update, dwell_pulses
from report_sequences import CASES, digest, native, read_json, same

from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_assessment import effort_limit_events
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_validation import validate_interval
from contact_transfer.paper_execution import CoupledEpisode
from contact_transfer.robot import Robot


def audit(
    root, task, mode, backend, *, point_control=None, dwell_direction=(1.0, -2.0, 1.0), allocation=None
):
    folder = root / task / mode / backend
    run = folder / "rollout"
    final = folder / "final"
    plan = read_json(final / "planning.json")
    if (
        not plan["planned"]
        or not plan["strict"]
        or plan["backend"] != backend
        or plan["task"] != task
        or plan["tolerance"] != 1.0e-6
        or [r["index"] for r in plan["intervals"]] != list(range(CASES[task]))
    ):
        raise ValueError("Expected all strict intervals")
    with TemporaryDirectory() as tmp:
        p, keys, _, contacts, _ = recorded(root, task, mode, Path(tmp))
        trajectories = []
        for k, row in enumerate(plan["intervals"]):
            path = final / f"interval{k}.npz"
            r = load_interval(path, row["endpoints_sha256"])
            check_update(plan, row, r)
            if (
                not row["passed"]
                or row["solution_sha256"] != digest(path)
                or not validate_interval(p, r, contacts[k], audit_work=True)["passed"]
            ):
                raise ValueError(f"Bad interval {k}")
            trajectories.append(r)
        episode = CoupledEpisode(p, keys, trajectories)
        radius = min(read_json(root / task / m / "keys/keys.json")[0]["rho"] for m in ("off", "on"))
        pulses = dwell_pulses(episode, dwell_direction, radius=radius)
        expected = json.loads(json.dumps([x.to_dict() for x in pulses]))
        efforts = np.concatenate([Robot(r.path, base_pose=r.base_pose).effort for r in p.robots])
    result, _ = native(
        final,
        task,
        backend,
        plan,
        run_folder=run,
        expected_disturbances=expected,
        realized_keys=folder.parent / "keys",
    )
    trace = ExecutionTrace.load(run / "native/execution.npz")
    same(result["passive_objects"], trace.metadata, result["passive_objects"].keys())
    control_variant(p, point_control)
    allocation_variant(p, allocation)
    policy = p.task_definition.configuration.execution
    observed = trace.metadata.get("online_allocation")
    if result.get("online_allocation") != observed or (observed is not None) != policy.online_allocation:
        raise ValueError("Wrong allocation mode")
    expected_filter, expected_gain = (
        (policy.point_force_filter_s, policy.force_k) if point_control is None else point_control
    )
    # Older executions used the fixed 10 ms filter and the task's configured gain.
    control = trace.metadata["controller_configuration"]
    if (point_control is not None or "point_force_filter_s" in control) and (
        control.get("mode") != policy.control_mode
        or control.get("point_force_filter_s") != expected_filter
        or control.get("force_k") != (expected_gain if policy.control_mode == "hybrid_feedback" else 0.0)
        or control.get("force_i") != (policy.force_i if policy.control_mode == "hybrid_feedback" else 0.0)
        or control.get("force_d") != list(policy.force_d)
    ):
        raise ValueError("Unexpected point feedback configuration")
    events = effort_limit_events(trace.time, trace.torque, trace.metadata["joint_names"], efforts)
    active = efforts > 0.0
    margin = float(np.min(efforts[active] - abs(trace.torque[:, active])))
    scope = result["scope"]
    if (
        events != result["effort_limit_events"]
        or margin != result["minimum_actuator_margin_Nm"]
        or scope["archived_indices"]
        or not scope["full_reoptimization"]
        or scope["dwell_test"]["direction"] != list(dwell_direction)
        or scope["dwell_test"]["common_radius"] != radius
        or scope["dwell_test"]["pulses"] != expected
        or abs(trace.time[0]) > 1.0e-10
        or abs(trace.time[-1] - episode.duration) > 1.0e-8
    ):
        raise ValueError("Mismatched replay")
    score = dict(
        plan_id=trace.metadata["plan_id"],
        execution_sha256=result["execution_sha256"],
        duration_s=result["duration_s"],
        execution_passed=result["execution_passed"],
        actuator_limit_samples=sum(x["samples"] for x in events),
        min_actuator_margin_Nm=margin,
        minimum_contact_fraction=min(
            v for v in result["maintained_contact_fraction"].values() if v is not None
        ),
        dwell=scope["dwell_test"],
    )
    if observed is not None:
        from audit_allocation import audit_decisions

        score["allocation"] = audit_decisions(run / "native", observed, episode)
    write_json(run / "audit.json", score)
    return score


def collect(root, out):
    rows = []
    for task in ("panel", "box", "assembly"):
        pulse = None
        for mode in ("on", "off"):
            source = root / task / mode
            dest = out / task / mode
            keys = source / "keys"
            meta = read_json(keys / "keys.json")
            if len(meta) != CASES[task] + 1:
                raise ValueError("Missing keyframes")
            for i, r in enumerate(meta):
                if (
                    not r["validation"]["passed"]
                    or r["source"]["source_robustness_enabled"] != (mode == "on")
                    or r["file_sha256"] != digest(keys / f"key{i}.npz")
                ):
                    raise ValueError("Unverified realization")
            shutil.copytree(
                keys, dest / "keys", ignore=shutil.ignore_patterns("task", "models"), dirs_exist_ok=True
            )
            first = None
            for method in ("ci-ddp-merit", "ipopt"):
                folder = source / method
                trials = []
                for path in sorted(folder.glob("batch*/planning.json")):
                    batch = read_json(path)
                    if (
                        batch["task"] != task
                        or batch["backend"] != method
                        or not batch["strict"]
                        or batch["tolerance"] != 1.0e-6
                        or batch["max_motion_iterations"] != 240
                    ):
                        raise ValueError("Unmatched protocol")
                    trials.extend(batch["intervals"])
                trials.sort(key=lambda r: r["index"])
                if [r["index"] for r in trials] != list(range(CASES[task])):
                    raise ValueError(f"Incomplete attempt {folder}")
                if first is not None:
                    for a, b in zip(first, trials):
                        same(a, b, ("index", "endpoints_sha256", "steps"))
                        if a.get("initial_sha256") != b.get("initial_sha256"):
                            raise ValueError("Unmatched external starting points")
                first = trials
                failed = [r["index"] for r in trials if not r["passed"]]
                row = dict(
                    task=task,
                    source=mode,
                    backend=method,
                    failed=failed,
                    attempted=len(trials),
                    cpu_s=sum(r["total_cpu_s"] for r in trials),
                    objective=None,
                    execution_passed=None,
                )
                if failed:
                    if (folder / "rollout/result.json").exists():
                        raise ValueError("Unexpected rollout for a failed plan")
                    write_json(dest / method / "attempts.json", trials)
                    for path in sorted(folder.glob("batch*/planning.json")):
                        shutil.copyfile(path, dest / method / f"{path.parent.name}.json")
                else:
                    score = audit(root, task, mode, method)
                    pulses = score["dwell"]["pulses"]
                    if pulse is not None and pulses != pulse:
                        raise ValueError("Disturbance mismatch")
                    pulse = pulses
                    row.update(objective=sum(r["objective"] for r in trials), **score)
                    shutil.copytree(folder / "final", dest / method / "final", dirs_exist_ok=True)
                    for name in ("input", "result", "audit"):
                        shutil.copyfile(folder / f"rollout/{name}.json", dest / method / f"{name}.json")
                rows.append(row)
    write_json(out / "summary.json", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    collect(args.root, args.output)
