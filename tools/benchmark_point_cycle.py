"""Validate point cycles through load transfer and release, including deterministic worker lag."""

import argparse
from pathlib import Path

import numpy as np
from replay_separation import prepare_panel, run
from replay_sequence import dwell_pulses
from report_sequences import digest, read_json

from contact_transfer.full_recording import write_json


def replay(root, reference, out, mode, method, lag_steps):
    source = root / "panel" / mode / method / "rollout"
    original = read_json(source / "audit.json")
    dwell = original["dwell"]
    folder = reference / "panel" / mode / method
    base = read_json(folder / "audit.json")
    path = folder / "native/execution.npz"
    if (
        digest(path) != base["execution_sha256"]
        or base["prior_execution_sha256"] != original["execution_sha256"]
        or base["external_disturbances"] != dwell["pulses"]
    ):
        raise ValueError("Unmatched reference execution")
    ep = prepare_panel(root, mode, method, out, 1500.0)
    pulses = dwell_pulses(ep, dwell["direction"], radius=dwell["common_radius"])
    result, trace = run(ep, out, pulses, point_cycle=True, allocation_lag_steps=lag_steps)
    for name in ("plan_id", "compiled_model_sha256", "external_disturbances"):
        if result[name] != base[name]:
            raise ValueError("Unmatched " + name)
    with np.load(path) as previous:
        if not np.array_equal(trace.time, previous["time"]):
            raise ValueError("Unmatched clock")
        diff = {}
        for name in ("q", "torque", "object_pose", "contact_wrench", "contact_time", "contact_gap"):
            current = getattr(trace, name)
            if not lag_steps and not np.array_equal(current, previous[name]):
                raise ValueError(f"Native cycle changed {name}")
            if name in ("q", "torque", "object_pose"):
                diff[name] = float(np.max(abs(current - previous[name])))
    report = read_json(out / "result.json")
    result.update(
        mode=mode,
        method=method,
        reference_sha256=base["execution_sha256"],
        clock_samples=len(trace.time),
        lag_steps=lag_steps,
        max_absolute_difference=diff,
        worker=trace.metadata.get("allocation_worker"),
        task=report["task_metrics"],
        tracking=report["object_tracking"],
        execution_passed=report["execution_passed"],
        minimum_actuator_margin_Nm=report["minimum_actuator_margin_Nm"],
        effort_limit_events=report["effort_limit_events"],
        accepted=report["online_allocation"]["passed_solves"],
        attempted=report["online_allocation"]["total_solves"],
    )
    write_json(out / "audit.json", result)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("reference", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--mode", choices=["on", "off"], default="off")
    cli.add_argument("--method", choices=["ipopt", "ci-ddp-merit"], default="ipopt")
    cli.add_argument("--lag-steps", type=int, default=0)
    a = cli.parse_args()
    replay(a.root, a.reference, a.out, a.mode, a.method, a.lag_steps)
