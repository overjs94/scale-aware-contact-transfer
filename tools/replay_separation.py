"""Replay an audited panel plan with a bounded, measured support velocity response."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from benchmark_dwell_response import load_episode
from benchmark_source_transfer import allocation_variant
from measure_pmi_pulse import trace_gaps
from measure_point_loads import point_loads
from replay_sequence import dwell_pulses
from report_sequences import digest, read_json

from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import run_full_episode
from contact_transfer.full_recording import write_json


def prepare_panel(root, mode, method, out, gain):
    folder = root / "panel" / mode / method
    ep, _ = load_episode(root, "panel", mode, folder / "final", out / "build")
    allocation_variant(ep.problem, (0.01, 0.03, "eigen"))
    task = ep.problem.task_definition
    task.configuration = replace(
        task.configuration, execution=replace(task.configuration.execution, separation_damping_Ns_m=gain)
    )
    return ep


def run(ep, out, pulses, *, point_cycle=False, allocation_lag_steps=0):
    native = out / "native"
    trace, controller, scene, geometry = run_full_episode(
        ep,
        native,
        disturbances=pulses,
        point_cycle=point_cycle,
        allocation_lag_steps=allocation_lag_steps,
        progress=lambda t, _: print(t, flush=True) if t % 5 == 0 else None,
    )
    report = assess(ep, trace, controller, scene, geometry=geometry)
    gaps = trace_gaps(ep, trace, scene, report)
    forces, series = point_loads(ep, trace, scene, report)
    response = np.array(
        [row.get("separation_N", [0.0] * len(ep.problem.specs)) for row in controller.logs]
    )
    active = np.flatnonzero(np.any(response > 0, axis=1))
    certificate = dict(
        execution_sha256=digest(native / "execution.npz"),
        control_sha256=digest(native / "control.json"),
        compiled_model_sha256=trace.metadata["compiled_model_sha256"],
        plan_id=trace.metadata["plan_id"],
        external_disturbances=json.loads(json.dumps(trace.metadata["external_disturbances"])),
        first_response_s=None if not len(active) else trace.time[active[0]],
        response_ticks=len(active),
        maximum_response_N=response.max(axis=0).tolist(),
        contacts=gaps,
        forces=forces,
        peak_support_N=max(series["environment_vertical_N"]),
        peak_edge_N=max(series["edge_grip_normal_N"]),
        passed=bool(
            report["execution_passed"]
            and not report["effort_limit_events"]
            and all(not x["failed_samples"] for x in forces.values())
            and all(not x["missing"] for x in gaps.values())
        ),
    )
    write_json(out / "result.json", report)
    return certificate, trace


def replay(root, mode, method, out, gain):
    folder = root / "panel" / mode / method / "rollout"
    base = read_json(folder / "audit.json")
    ep = prepare_panel(root, mode, method, out, gain)
    ref = base["dwell"]
    pulses = dwell_pulses(ep, ref["direction"], radius=ref["common_radius"])
    if digest(folder / "native/execution.npz") != base["execution_sha256"]:
        raise ValueError("Unmatched original execution")
    result, trace = run(ep, out, pulses)
    if (
        ref["pulses"] != result["external_disturbances"]
        or result["compiled_model_sha256"]
        != read_json(folder / "result.json")["native"]["compiled_model_sha256"]
    ):
        raise ValueError("Different external loads or models")
    t = result["first_response_s"]
    n = len(trace.torque) if t is None else round(t / trace.metadata["timestep"])
    with np.load(folder / "native/execution.npz") as f:
        for name in ("time", "q", "torque", "object_pose"):
            if not np.array_equal(getattr(trace, name)[:n], f[name][:n]):
                raise ValueError(f"Pre-feedback mismatch in {name}")
    result.update(
        matched_ticks=n, prior_execution_sha256=base["execution_sha256"], original_plan_id=base["plan_id"]
    )
    write_json(out / "audit.json", result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("mode", choices=["on", "off"])
    parser.add_argument("method", choices=["ipopt", "ci-ddp-merit"])
    parser.add_argument("out", type=Path)
    parser.add_argument("--gain", type=float, default=1500.0)
    args = parser.parse_args()
    replay(args.root, args.mode, args.method, args.out, args.gain)
