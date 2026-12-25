"""Matched source and force-mobility ablations with shared joint realizations."""

import argparse
import shutil
from pathlib import Path

from benchmark_lift_holdout import (
    METHODS,
    MODES,
    ROOT,
    audit_run,
    certify,
    dispatch,
    execute,
    jobs,
    load_plan,
    support_geometry,
)
from report_sequences import digest, read_json, same

from contact_transfer.full_recording import write_json

TARGET = dict(geometry_weight=1.0, effort_weight=1.0, posture_weight=0.2, margin_weight=0.5, radius_m=0.008)
STAGES = ("nominal", "slow", "intermediate")


def protocol(stage):
    if stage not in STAGES:
        raise ValueError("Unknown mobility")
    spec = read_json(ROOT / "protocol.json")
    spec["plants"] = {"mass": spec["plants"]["mass"]}
    if stage == "intermediate":
        # Geometric midpoint of the response times at constant static compliance.
        spec["control"]["guard"]["force_mobility_m_per_Ns"] = 0.000565685424949238
        spec["control"]["admittance_time_constant_s"] = 0.282842712474619
    if stage == "slow":
        spec["control"]["guard"]["force_mobility_m_per_Ns"] = 0.0008
    return spec


def config(mode, backend):
    base = read_json(ROOT / f"plans/{mode}/rb5-{backend}/planning.json")
    return dict(base["config"], joint_target=TARGET, precheck_dwell=True)


def solve(root):
    import casadi as ca

    from contact_transfer.transfer_lift import lift_keys, optimize_lift, setup

    old = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        for mode in MODES:
            record = None
            for method in METHODS:
                folder = root / f"plans/{mode}/rb5-{method}"
                folder.mkdir(exist_ok=False, parents=True)
                p = setup(folder, "rb5", config(mode, method))
                lift_keys(p, target_record=record)
                record = p.target_record
                optimize_lift(p, method, folder, strict_pmi=True)
    finally:
        ca.GlobalOptions.setMaxNumDir(old)


def verify_plans(root, spec):
    certificates = {}
    for mode in MODES:
        first = None
        for method in METHODS:
            folder = root / f"plans/{mode}/rb5-{method}"
            report = read_json(folder / "planning.json")
            if (
                report["backend"] != method
                or report["config"] != config(mode, method)
                or not report["strict"]
                or report["tolerance"] != 1.0e-6
                or report["source"]["source_robustness_enabled"] != (mode == "on")
            ):
                raise ValueError("Invalid plan treatment")
            if first is not None:
                same(first, report, ("config", "source", "target_realization"))
            first = report
            p, _ = load_plan(folder)
            if p.target_record != report["target_realization"]:
                raise ValueError("Target failed reproduction")
            certificates[mode, method] = certify(folder, p, spec)
    return certificates


def run(root, workers):
    verify_plans(root, protocol("nominal"))
    for stage in STAGES:
        dispatch(execute, list(jobs(root / stage, protocol(stage), root / "plans")), workers)


def audit(root, archive, *, rescore=True):
    certs = verify_plans(root, protocol("nominal"))
    cache, models, rows = {}, {}, []
    for (mode, method), cert in certs.items():
        write_json(archive / f"certificates/{mode}/{method}.json", cert)
        path = Path(f"plans/{mode}/rb5-{method}")
        (archive / path).mkdir(parents=True, exist_ok=True)
        for name in ("planning.json", "interval0.npz", "interval1.npz", "interval2.npz"):
            shutil.copyfile(root / path / name, archive / path / name)
    for stage in STAGES:
        spec = protocol(stage)
        for folder, path, opts, control in jobs(root / stage, spec, root / "plans"):
            if rescore:
                score = audit_run(folder, path, opts, control, cache, spec)
                write_json(path / "audit.json", score)
                write_json(path / "geometry.json", support_geometry(path, path, models))
            dest = archive / path.relative_to(root)
            dest.mkdir(parents=True, exist_ok=True)
            for name in ("result.json", "geometry.json", "audit.json"):
                shutil.copyfile(path / name, dest / name)
            score = read_json(path / "audit.json")
            if (
                digest(path / "execution.npz") != score["trace_sha256"]
                or digest(path / "result.json") != score["result_sha256"]
            ):
                raise ValueError("Trace changed after scoring")
    rows = paired(archive)
    write_json(archive / "summary.json", rows)
    return rows


def paired(root):
    """Keep all failures and compare only runs with the same stimuli and model."""
    import json

    rows = []
    reference = None
    for stage in STAGES:
        spec = protocol(stage)
        for folder, path, options, control in jobs(root / stage, spec, root / "plans"):
            mode, method, label = path.parts[-3:]
            score = read_json(path / "audit.json")
            geometry = read_json(path / "geometry.json")
            result = read_json(path / "result.json")
            pulses = json.loads(json.dumps([p.to_dict() for p in options.get("disturbances", [])]))
            same(control, result, control.keys())
            same(score, geometry, ("trace_sha256",))
            if (
                score["result_sha256"] != digest(path / "result.json")
                or result["plant"] != options["plant"]
                or result.get("external_disturbances", []) != pulses
                or score["plan_id"] != result["plan_id"]
                or score["model"] != result["compiled_model_sha256"]
                or geometry["missing"] != score["missed_by_contact"][3]
            ):
                raise ValueError("Unmatched trace, physical schedule or geometry")
            if reference is not None:
                same(reference, score, ("model",))
            reference = score
            original = read_json(root / "nominal/mass" / mode / method / "baseline/audit.json")
            same(original, score, ("plan_id", "initial_pose", "model"))
            if label != "baseline":
                baseline = read_json(path.parent / "baseline/audit.json")
                same(score["windows"][label], baseline["windows"][label], ("prefix",))
            rows.append(
                dict(
                    stage=stage,
                    source=mode,
                    solver=method,
                    condition=label,
                    **score,
                    peak_gap_m=geometry["peak_gap_m"],
                    separated=geometry["separated"],
                )
            )
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("plan", "run", "audit"))
    parser.add_argument("root", type=Path)
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.stage == "plan":
        solve(args.root)
    elif args.stage == "run":
        run(args.root, args.workers)
    elif args.archive:
        audit(args.root, args.archive)
    else:
        parser.error("--archive required for audit")


if __name__ == "__main__":
    main()
