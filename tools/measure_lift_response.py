"""Compare archived RBY1/RB5 panel pulses with their exact no-load controls."""

import argparse
import json
from pathlib import Path

import numpy as np
from benchmark_dwell_response import difference
from report_sequences import digest, read_json

from contact_transfer.full_recording import write_json


def load(root, row, name):
    stage = "heldout" if name == "orthogonal" else "intermediate"
    path = root / stage / "mass" / row["source"] / row["solver"] / name / "execution.npz"
    if digest(path) != row["trace_sha256"]:
        raise ValueError("Trace differs from the selected lift report")
    with np.load(path) as f:
        meta = json.loads(str(f["metadata_json"]))
        if (
            meta["plan_id"] != row["plan_id"]
            or meta["compiled_model_sha256"] != row["model"]
            or meta["pose_convention"] != "world_xyz_xyzw"
            or meta["object_pose_prescribed"]
        ):
            raise ValueError("Unexpected plan, model or pose convention")
        return meta, {k: f[k] for k in ("time", "object_pose", "q", "torque")}


def paired(free, loaded):
    base, a = free
    meta, b = loaded
    if base.get("external_disturbances") or len(meta["external_disturbances"]) != 1:
        raise ValueError("Need a no-pulse reference and a single disturbance")
    for key in (
        "plan_id",
        "compiled_model_sha256",
        "object_names",
        "plant",
        "guard",
        "lift_control",
        "admittance_time_constant_s",
        "timestep",
        "engine_version",
    ):
        if base[key] != meta[key]:
            raise ValueError(f"Mismatched {key}")
    pulse = meta["external_disturbances"][0]
    dt = meta["timestep"]
    start = pulse["start"]
    end = start + pulse["duration"]
    times = np.asarray([start, end, end + 0.5])
    i, j, k = np.rint(times / dt).astype(int)
    if (
        not 0 < i < j < k < len(a["time"])
        or not np.allclose([i * dt, j * dt, k * dt], times, rtol=0, atol=1e-9)
        or not np.array_equal(a["time"], b["time"])
        or not np.allclose(a["time"], np.arange(len(a["time"])) * dt, rtol=0, atol=1e-8)
        or not all(np.array_equal(a[key][: i + 1], b[key][: i + 1]) for key in ("object_pose", "q"))
        or not np.array_equal(a["torque"][:i], b["torque"][:i])
    ):
        raise ValueError("Clock or pre-pulse state mismatch")
    body = meta["object_names"].index(pulse["body"])

    def window(first, last):
        return difference(
            a["object_pose"][first : last + 1, body], b["object_pose"][first : last + 1, body]
        )

    return dict(event=pulse, pulse=window(i, j), recovery=window(j, k))


def run(root, reports, output):
    rows = [r for r in read_json(reports / "summary.json") if r["stage"] == "intermediate"]
    held = read_json(reports / "orthogonal/summary.json")["trials"]

    def one(source, solver, name):
        candidates = held if name == "orthogonal" else rows
        (r,) = [
            x
            for x in candidates
            if (x["source"], x["solver"], x.get("condition", "orthogonal")) == (source, solver, name)
        ]
        return r

    conditions = {}
    results = []
    for mode in ("on", "off"):
        for solver in ("ipopt", "ci-ddp-merit"):
            baseline = one(mode, solver, "baseline")
            free = load(root, baseline, "baseline")
            for key in ("early", "late", "orthogonal"):
                row = one(mode, solver, key)
                response = paired(free, load(root, row, key))
                if response["event"] != conditions.setdefault(key, response["event"]):
                    raise ValueError("Unmatched physical disturbances")
                results.append(
                    dict(
                        source=mode,
                        solver=solver,
                        condition=key,
                        plan_id=row["plan_id"],
                        no_pulse_sha256=baseline["trace_sha256"],
                        trace_sha256=row["trace_sha256"],
                        **response,
                    )
                )
    write_json(output, results)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("reports", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    run(args.root, args.reports, args.output)
