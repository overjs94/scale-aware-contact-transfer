"""Frozen controller check in a direction omitted from tuning."""

import argparse
import shutil
from pathlib import Path

from benchmark_joint_lift import (
    audit_run,
    dispatch,
    execute,
    jobs,
    protocol,
    support_geometry,
    verify_plans,
)
from lift_contact_windows import measure
from report_sequences import read_json

from contact_transfer.full_recording import write_json


def heldout():
    spec = protocol("intermediate")
    spec["pulses"] = {"orthogonal": dict(start_s=4.25, duration_s=0.5, direction=[1, 1, 1])}
    return spec


def run(root, out, workers):
    spec = heldout()
    verify_plans(root, spec)
    trials = [j for j in jobs(root / "heldout", spec, root / "plans") if j[1].name == "orthogonal"]
    dispatch(execute, trials, workers)
    score(root, out)


def score(root, out):
    spec = heldout()
    cache, models, rows = {}, {}, []
    for f, path, options, c in jobs(root / "heldout", spec, root / "plans"):
        if path.name != "orthogonal":
            continue
        mode, solver = path.parts[-3:-1]
        record = out / mode / solver
        record.mkdir(parents=True, exist_ok=True)
        baseline = root / "intermediate/mass" / mode / solver / "baseline"
        reference = measure(baseline / "execution.npz", spec["pulses"]["orthogonal"])
        nominal = read_json(baseline / "audit.json")
        test = audit_run(f, path, options, c, cache, spec)
        if (
            nominal["trace_sha256"] != reference["trace_sha256"]
            or test["windows"]["orthogonal"]["prefix"] != reference["prefix_sha256"]
            or any(test[k] != nominal[k] for k in ("model", "plan_id", "initial_pose"))
        ):
            raise ValueError("Unmatched controller, plan or history")
        shutil.copyfile(path / "result.json", record / "result.json")
        write_json(record / "audit.json", test)
        geometry = support_geometry(path, record, models)
        write_json(record / "geometry.json", geometry)
        rows.append(
            dict(
                source=mode,
                solver=solver,
                baseline_sha256=reference["trace_sha256"],
                separated=geometry["separated"],
                **test,
            )
        )
    write_json(out / "summary.json", dict(protocol=spec, trials=rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    run(args.root, args.output, args.workers)
