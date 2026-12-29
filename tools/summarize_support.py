"""Collect audited physical comparisons, preserving failures and raw handoff windows."""

import argparse
import itertools
import shutil
from pathlib import Path

import numpy as np
from report_sequences import read_json, same

from contact_transfer.full_recording import write_json


def archive_run(folder, dest):
    dest.mkdir(parents=True, exist_ok=True)
    for name in ("input", "result", "audit"):
        shutil.copyfile(folder / f"rollout/{name}.json", dest / f"{name}.json")
    for name in ("contact", "point-loads"):
        shutil.copyfile(folder / f"{name}.json", dest / f"{name}.json")
    audit, report, contact, loads = [
        read_json(dest / f"{name}.json") for name in ("audit", "result", "contact", "point-loads")
    ]
    for data in (contact, loads):
        same(data, audit, ("execution_sha256", "plan_id"))
    same(report["native"], audit, ("plan_id",))
    same(report, audit, ("execution_passed", "duration_s"))
    allocation = audit["allocation"]
    if report["online_allocation"]["policy"]["allocation_profile"] != "compliant":
        raise ValueError("Mismatched allocator")
    targets = list(report["object_tracking"].values())
    gaps = list(contact["loaded_contacts"].values())
    return dict(
        passed=report["execution_passed"],
        duration_s=audit["duration_s"],
        max_position_mm=1000 * max(t["maximum_position_error_m"] for t in targets),
        final_position_mm=1000 * max(t["final_position_error_m"] for t in targets),
        min_contact=audit["minimum_contact_fraction"],
        missing=sum(c["missing"] for c in gaps),
        pulse_missing=sum(c["pulse_missing"] for c in gaps),
        longest_ms=max((1000 * (b - a) for c in gaps for a, b in c["missing_windows_s"]), default=0.0),
        violations=sum(t["failed_samples"] for t in loads["interfaces"].values()),
        saturated=audit["actuator_limit_samples"],
        min_margin_Nm=audit["min_actuator_margin_Nm"],
        solves=allocation["solves"],
        rejected=allocation["rejected"],
        corrected=allocation["corrected_commands"],
        largest_adjustment_N=allocation["peak_weighted_correction_N"],
    )


def compare_handoff(knot, folder, dest):
    before = read_json(knot / "rollout/audit.json")
    after = read_json(folder / "rollout/audit.json")
    same(before, after, ("plan_id", "dwell", "duration_s"))
    same(
        *[read_json(f / "rollout/result.json")["native"] for f in (knot, folder)],
        ("compiled_model_sha256", "initial_pose_sha256", "controller_configuration", "timestep"),
    )
    window = []
    stats = {}
    for label, f in [("knot", knot), ("compliant", folder)]:
        series = np.genfromtxt(f / "forces.csv", delimiter=",", names=True)
        t = series["time_s"]
        mask = (t >= 21.74) & (t <= 25.30)
        if (
            len(t) != 30581
            or not np.allclose(t, np.arange(len(t)) * 0.001, atol=1.0e-9, rtol=0)
            or mask.sum() != 3561
        ):
            raise ValueError("Expected the complete matched 1 ms panel trace")
        edge = series["edge_grip_normal_N"][mask]
        jig = series["environment_vertical_N"][mask]
        stats[label] = dict(
            peak_edge_N=float(max(edge)),
            peak_jig_N=float(max(jig)),
            first_jig_s=float(t[mask][jig > 0.1][0]),
        )
        window.extend([edge, jig])
    np.savetxt(
        dest / "handoff.csv",
        np.column_stack([t[mask], *window]),
        fmt="%.12g",
        delimiter=",",
        comments="",
        header="time_s,knot_edge_N,knot_jig_N,compliant_edge_N,compliant_jig_N",
    )
    return stats


def collect(root, prior, out):
    rows = []
    for group, tasks, methods, direction in [
        ("control", ("panel",), ("ipopt", "ci-ddp-merit"), [0, 0, -1]),
        ("novel", ("panel", "box", "assembly"), ("ipopt",), [2, -1, -3]),
    ]:
        for task, method in itertools.product(tasks, methods):
            pulse = None
            for mode in ("on", "off"):
                rel = Path(task) / mode / method
                folder = root / group / rel
                dest = out / group / rel
                summary = archive_run(folder, dest)
                dwell = read_json(dest / "audit.json")["dwell"]
                if dwell["direction"] != direction or (pulse is not None and pulse != dwell["pulses"]):
                    raise ValueError("Unmatched paired disturbances")
                pulse = dwell["pulses"]
                if group == "control":
                    summary["handoff"] = compare_handoff(prior / rel, folder, dest)
                rows.append(dict(group=group, task=task, method=method, mode=mode, **summary))
    write_json(out / "summary.json", rows)
    for mode in ("on", "off"):
        src = root / "lift" / mode
        dest = out / "lift" / mode
        dest.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(src / "audit.json", dest / "audit.json")
        for label in ("original", "eigen"):
            shutil.copyfile(src / label / "result.json", dest / f"{label}.json")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("prior", type=Path, help="Earlier Knot replay tree including regenerated forces.csv")
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    collect(args.root, args.prior, args.out)
