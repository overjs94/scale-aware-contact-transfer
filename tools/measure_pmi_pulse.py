"""Measure free body motion during an audited keyframe disturbance."""

import argparse
import json
from pathlib import Path

import numpy as np
from report_sequences import digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_recording import write_json


def excursion(time, pose, start, duration, dt):
    """Peak translation and shortest rotation relative to the state at pulse onset."""
    if dt <= 0 or duration <= 0 or start < 0 or not np.isfinite([dt, duration, start]).all():
        raise ValueError("Invalid pulse clock")
    i, j = np.rint(np.array([start, start + duration]) / dt).astype(int)
    if not 0 <= i < j < len(time) or pose.shape != (len(time), 7):
        raise ValueError("Missing pulse data")
    if not np.allclose(time[i : j + 1], np.arange(i, j + 1) * dt, rtol=0, atol=1e-8):
        raise ValueError("Incomplete pulse clock")
    if not np.allclose(time[[i, j]], [start, start + duration], rtol=0, atol=1e-8):
        raise ValueError("Pulse is not aligned with trace samples")
    q = pose[i : j + 1]
    if not np.isfinite(q).all() or not np.allclose(np.linalg.norm(q[:, 3:], axis=1), 1, rtol=0, atol=1e-6):
        raise ValueError("Invalid recorded pose")
    shift = np.linalg.norm(q[:, :3] - q[0, :3], axis=1)
    rot = Rotation.from_quat(q[:, 3:])
    angle = (rot[0].inv() * rot).magnitude()
    return dict(
        samples=len(shift),
        peak_m=float(shift.max()),
        peak_rad=float(angle.max()),
        end_m=float(shift[-1]),
        end_rad=float(angle[-1]),
    )


def measure(rollout):
    score = read_json(rollout / "audit.json")
    trace = rollout / "native/execution.npz"
    if digest(trace) != score["execution_sha256"]:
        raise ValueError("Trace differs from the audited execution")
    with np.load(trace) as data:
        meta = json.loads(str(data["metadata_json"]))
        time, poses = data["time"], data["object_pose"]
    pulses = score["dwell"]["pulses"]
    if (
        not pulses
        or meta["external_disturbances"] != pulses
        or meta["plan_id"] != score["plan_id"]
        or meta["pose_convention"] != "world_xyz_xyzw"
    ):
        raise ValueError("Unmatched pulse or plan")
    bodies = []
    for pulse in pulses:
        name = pulse["body"]
        pose = poses[:, meta["object_names"].index(name)]
        metrics = excursion(time, pose, pulse["start"], pulse["duration"], meta["timestep"])
        bodies.append(dict(body=name, **metrics))
    return dict(plan_id=score["plan_id"], execution_sha256=score["execution_sha256"], responses=bodies)


def reconstruct(rollout):
    """Load the verified plan, scene and matching physical trace for contact diagnostics."""
    from tempfile import TemporaryDirectory

    from benchmark_source_transfer import recorded

    from contact_transfer.execution import ExecutionTrace
    from contact_transfer.full_recording import load_interval
    from contact_transfer.full_scene import build_scene
    from contact_transfer.paper_execution import CoupledEpisode

    root = rollout.parents[3]
    task, mode, backend = rollout.parts[-4:-1]
    result = read_json(rollout / "result.json")
    plan = rollout.parent / "final"
    meta = read_json(plan / "planning.json")
    if meta["task"] != task or meta["backend"] != backend or not meta["planned"]:
        raise ValueError("Expected a complete matching plan")
    audit = read_json(rollout / "audit.json")
    if digest(rollout / "native/execution.npz") != audit["execution_sha256"]:
        raise ValueError("Trace differs from the audited execution")
    trace = ExecutionTrace.load(rollout / "native/execution.npz")
    if trace.metadata["plan_id"] != audit["plan_id"]:
        raise ValueError("Trace plan mismatch")
    with TemporaryDirectory() as tmp:
        problem, keys, _, contacts, _ = recorded(root, task, mode, Path(tmp) / "model")
        solutions = []
        for row in meta["intervals"]:
            path = plan / f"interval{row['index']}.npz"
            if row["solution_sha256"] != digest(path):
                raise ValueError("Interval file mismatch")
            solutions.append(load_interval(path, row["endpoints_sha256"]))
        episode = CoupledEpisode(problem, keys, solutions, contacts_by_interval=contacts)
        scene = build_scene(
            problem, Path(tmp) / "scene.xml", timestep=trace.metadata["timestep"], contacts_enabled=True
        )
    return episode, trace, scene, result


def loaded_gaps(rollout):
    return trace_gaps(*reconstruct(rollout))


def trace_gaps(episode, trace, scene, result):
    """Locate losses on the same loaded samples as the original assessment."""
    from contact_transfer.full_assessment import (
        measured_contact_flags,
        planned_normal_reactions,
    )
    from contact_transfer.full_trajectory import phase_mode

    problem, keys = episode.problem, episode.keyframes
    flags = measured_contact_flags(episode, trace, scene)
    clock = trace.time[:-1]
    pulse = np.zeros(len(clock), bool)
    dt = trace.metadata["timestep"]
    for event in trace.metadata["external_disturbances"]:
        a, b = np.rint(np.array([event["start"], event["start"] + event["duration"]]) / dt).astype(int)
        pulse[a:b] = True
    records = {}
    for i, (feature, cap) in enumerate(
        zip(problem.task_definition.features, problem.hardware_capabilities, strict=True)
    ):
        required = np.array(
            [
                t >= episode.preparation + 0.1
                and episode.attached(i, t)
                and phase_mode(keys[episode.phase(t)[0]].phase, feature) == "holding"
                for t in clock
            ]
        )
        name = feature.id
        if cap.kind == "P":
            required &= planned_normal_reactions(episode, name, clock) > 0.1
        missed = required & ~flags[:-1, i]
        count = int(required.sum())
        rate = float(flags[:-1, i][required].mean()) if count else None
        if (
            count != result["required_loaded_contact_samples"][name]
            or rate != result["maintained_contact_fraction"][name]
        ):
            raise ValueError("Loaded sample mask differs from the execution report")
        edges = np.flatnonzero(np.diff(np.r_[False, missed, False])).reshape(-1, 2)
        records[name] = dict(
            required=count,
            missing=int(missed.sum()),
            pulse_required=int((pulse & required).sum()),
            pulse_missing=int((pulse & missed).sum()),
            missing_windows_s=trace.time[edges].tolist(),
        )
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--contact-gaps",
        action="store_true",
        help="Reconstruct the loaded-contact sample mask from the original plan",
    )
    args = parser.parse_args()
    entry = measure(args.rollout)
    if args.contact_gaps:
        entry["loaded_contacts"] = loaded_gaps(args.rollout)
    write_json(args.output, entry)
