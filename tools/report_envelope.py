"""Fail closed on missing trials, tampered prefixes, mismatched loads or out-of-box runs."""

import argparse
import shutil
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from benchmark_margin_pairs import make_pulse, trace_hash
from report_sequences import digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_recording import write_json

MODES = ("on", "off")


def paired(design, source, *, shards):
    pairs = []
    reference_mass = None
    for i, case in enumerate(design["cases"]):
        name = case["name"]
        rows = {}
        for mode in MODES:
            path = source / mode
            if shards:
                path = path / str(i % shards)
            row = read_json(path / f"{name}.json")
            if reference_mass is None:
                reference_mass = row["mass_kg"] / case["mass"]
            if (
                row["mode"] != mode
                or row["name"] != name
                or row["mass_kg"] != reference_mass * case["mass"]
            ):
                raise ValueError("Mismatched trial identities or mass")
            pulse = row["pulse"]
            expected = make_pulse(design, case, pulse["body"])
            if (
                expected.start != pulse["start"]
                or expected.duration != pulse["duration"]
                or pulse["profile"] != "sin_squared"
                or pulse["point_body_m"] != [0.0, 0.0, 0.0]
                or not np.allclose(expected.force_world_N, pulse["force_world_N"], atol=1e-12, rtol=0)
                or not np.allclose(expected.moment_world_Nm, pulse["moment_world_Nm"], atol=1e-12, rtol=0)
                or len(row["component_utilization"]) != 6
                or max(row["component_utilization"]) != row["peak_utilization"]
                or not 0 < row["peak_utilization"] <= 1.0
                or row["updates"] != 190
            ):
                raise ValueError(f"Incorrect waveform or domain in {path / name}")
            status = (
                row["absolute"]["peak_m"] <= 0.008
                and row["absolute"]["peak_rad"] <= 0.06
                and row["minimum_retention"] >= 0.99
                and row["force_violations"] == 0
                and row["saturations"] == 0
            )
            if row["dwell_passed"] != status or row["continuous_contact"] != (row["missed"] == 0):
                raise ValueError("Different acceptance rule")
            rows[mode] = row
        if rows["on"]["pulse"] != rows["off"]["pulse"] or rows["on"]["mass_kg"] != rows["off"]["mass_kg"]:
            raise ValueError("Unmatched ON/OFF load")
        pairs.append(rows)
    return dict(
        count=len(pairs),
        passed={m: sum(p[m]["dwell_passed"] for p in pairs) for m in MODES},
        only={
            m: [p[m]["name"] for p in pairs if p[m]["dwell_passed"] and not p[other]["dwell_passed"]]
            for m, other in [MODES, MODES[::-1]]
        },
        max_utilization=max(p[m]["peak_utilization"] for p in pairs for m in MODES),
        pairs=pairs,
    )


def full(folder, out, pair, design):
    columns = {}
    for mode in MODES:
        source = folder / mode
        dest = out / mode
        dest.mkdir(exist_ok=True, parents=True)
        r = read_json(source / "result.json")
        a = read_json(source / "audit.json")
        for key, file in [("execution_sha256", "execution.npz"), ("control_sha256", "control.json")]:
            if digest(source / "native" / file) != a[key]:
                raise ValueError("Unmatched native trace")
        # A 3.9 s rollout has 3901 state samples and 3900 torque samples.
        with np.load(source / "native/execution.npz") as raw:
            n = 3900
            window = SimpleNamespace(
                **{k: raw[k][: n + (k != "torque")] for k in ("q", "time", "torque", "object_pose")}
            )
            if trace_hash(window, n) != a["prefix_sha256"]:
                raise ValueError("Mismatched control prefix")
            a["dwell_sha256"] = trace_hash(window, n + 1)
            pose = window.object_pose[2100:, 0]
            ref = design["keys"][mode]["pose"]
            columns["time_s"] = window.time[2100:]
            columns[mode + "_mm"] = 1000 * np.linalg.norm(pose[:, :3] - ref[:3], axis=1)
            columns[mode + "_rad"] = (
                Rotation.from_quat(ref[3:]).inv() * Rotation.from_quat(pose[:, 3:])
            ).magnitude()
        if pair is not None:
            row = pair[mode]
            if (
                a["external_disturbances"] != [row["pulse"]]
                or a["compiled_model_sha256"] != row["model_sha256"]
                or a["dwell_sha256"] != row["sample_sha256"]
                or not np.allclose(
                    a["component_utilization"], row["component_utilization"], atol=1.0e-12, rtol=0
                )
            ):
                raise ValueError("Full execution does not reproduce the dwell")
        if a["passed"] != (
            r["execution_passed"]
            and not r["effort_limit_events"]
            and all(not v["failed_samples"] for v in a["forces"].values())
            and all(not v["missing"] for v in a["contacts"].values())
        ):
            raise ValueError("Invalid full trial assessment")
        decisions = read_json(source / "native/allocation.json")
        misses = [x["time"] for x in decisions if not x["accepted"]]
        if (
            len(misses)
            != r["online_allocation"]["total_solves"] - r["online_allocation"]["passed_solves"]
        ):
            raise ValueError("Mismatched allocation rejection count")
        a.update(
            allocation_sha256=digest(source / "native/allocation.json"),
            first_rejected_request_s=misses[0] if misses else None,
            original_execution_passed=r["execution_passed"],
            strict_continuity_passed=a["passed"],
        )
        write_json(dest / "audit.json", a)
        shutil.copyfile(source / "result.json", dest / "result.json")
    np.savetxt(
        out / "dwell.csv",
        np.column_stack(list(columns.values())),
        delimiter=",",
        comments="",
        header=",".join(columns),
        fmt="%.12g",
    )


def archive(root, out):
    out.mkdir(exist_ok=True, parents=True)
    for name in (
        "baseline",
        "final-loop",
        "design",
        "refine",
        "box-on",
        "box-off",
        "assembly-on",
        "assembly-off",
    ):
        shutil.copyfile(root / f"{name}.json", out / f"{name}.json")
    design = read_json(out / "design.json")
    refinement = read_json(out / "refine.json")
    if refinement["parent_sha256"] != digest(out / "design.json"):
        raise ValueError("Different design for intensity sweep")
    broad = paired(design, root / "batch", shards=2)
    write_json(out / "screen.json", broad)
    sweep = paired(refinement, root / "refined" / "ipopt", shards=0)
    write_json(out / "sweep.json", sweep)
    ci = paired(refinement, root / "refined" / "ci-ddp-merit", shards=0)
    write_json(out / "ci-ddp.json", ci)
    for method in ("ipopt", "ci-ddp-merit"):
        for mode in MODES:
            src = root / "panel" / mode / method
            dest = out / "panel" / mode / method
            dest.mkdir(exist_ok=True, parents=True)
            for key, file in [("execution_sha256", "execution.npz"), ("control_sha256", "control.json")]:
                if digest(src / "native" / file) != read_json(src / "audit.json")[key]:
                    raise ValueError("Different handoff trace")
            for f in ("audit.json", "result.json"):
                shutil.copyfile(src / f, dest / f)
    for method, comparison in (("ipopt", sweep), ("ci-ddp-merit", ci)):
        name = "corner15"
        pair = next(p for p in comparison["pairs"] if p["on"]["name"] == "c15_950")
        original = next(p for p in broad["pairs"] if p["on"]["name"] == name)
        for mode in MODES:
            if pair[mode]["pulse"] != original[mode]["pulse"]:
                raise ValueError("The follow-up challenge is not the original load")
            if method == "ipopt" and pair[mode]["sample_sha256"] != original[mode]["sample_sha256"]:
                raise ValueError("The first disturbance did not repeat")
        full(root / "confirmations" / name / method, out / "full" / name / method, pair, design)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    archive(**vars(parser.parse_args()))
