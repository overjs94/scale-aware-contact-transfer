"""Reapply the paired keyframe challenge through the full, unchanged panel motion."""

import argparse
from pathlib import Path

import numpy as np
from benchmark_margin_pairs import make_pulse, trace_hash, utilization
from replay_separation import prepare_panel, run
from report_sequences import digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_recording import write_json


def confirm(root, design_path, name, mode, method, out):
    design = read_json(design_path)
    case = next(x for x in design["cases"] if x["name"] == name)
    if case["mass"] != 1:
        raise ValueError("Full confirmation expects the nominal mass")
    ep = prepare_panel(root, mode, method, out, 1500.0)
    key = design["keys"][mode]
    task = ep.problem.task_definition
    if (
        key["key_sha256"] != digest(root / "panel" / mode / "keys/key0.npz")
        or ep.keyframes[0].rho != key["rho"]
        or not np.array_equal(np.diag(ep.problem.task_load(np.array(key["pose"])).D), key["scale"])
    ):
        raise ValueError("Frozen key does not match the envelope")
    pulse = make_pulse(design, case, "object_urdf_" + task.object.tree.root)
    if (
        pulse.start < ep.preparation
        or pulse.start + pulse.duration > ep.preparation + ep.trajectories[0].dt.sum()
    ):
        raise ValueError("Disturbance must fit the first stationary key")
    audit, trace = run(ep, out, [pulse])
    n = round(3.9 / trace.metadata["timestep"])
    axes = utilization(
        Rotation.from_quat(trace.object_pose[:, 0, 3:]),
        trace.time,
        pulse,
        key["scale"],
        design["common_radius"],
        np.zeros(3),
        np.zeros(3),
    )
    audit.update(
        mode=mode,
        method=method,
        name=name,
        design_sha256=digest(design_path),
        component_utilization=axes,
        prefix_sha256=trace_hash(trace, n),
    )
    write_json(out / "audit.json", audit)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("design_path", type=Path)
    parser.add_argument("name")
    parser.add_argument("mode", choices=["on", "off"])
    parser.add_argument("method", choices=["ipopt", "ci-ddp-merit"])
    parser.add_argument("out", type=Path)
    confirm(**vars(parser.parse_args()))
