"""Compare guarded position control and online allocation on fixed RBY1/RB5 lift plans."""

import argparse
import json
from pathlib import Path

import numpy as np
from benchmark_joint_lift import protocol
from replay_lift import run
from report_sequences import digest, read_json, same

from contact_transfer.contacts import contact_basis
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_recording import write_json
from contact_transfer.perturbations import WrenchPulse
from contact_transfer.transfer_lift import GROUPS

BASE = Path("docs/validation/pmi-target")


def load_case(mode):
    spec = protocol("intermediate")
    folder = BASE / "plans" / mode / "rb5-ipopt"
    report = read_json(folder / "planning.json")
    direction = np.array([2.0, -1.0, -3.0])
    force = spec["pulse_peak_N"] * direction / np.linalg.norm(direction)
    bounds = read_json(BASE / "certificates" / mode / "ipopt.json")["capacity"]["mass"]["bound_N"]
    if not np.all(abs(force) < bounds) or report["config"]["source_robustness"] != (mode == "on"):
        raise ValueError("Mismatched force certificate")
    return folder, report, spec, WrenchPulse("panel", 3.6, 0.5, tuple(force)), bounds


def execute(root, mode, variant):
    folder, report, spec, pulse, _ = load_case(mode)
    return run(
        folder,
        root / mode / variant,
        report["config"],
        "admittance",
        True,
        plant=spec["plants"]["mass"],
        disturbances=[pulse],
        allocation_kernel=None if variant == "original" else "eigen",
        **spec["control"],
    )


def check_requests(path, report, info):
    if digest(path) != info["log_sha256"]:
        raise ValueError("Edited lift allocation")
    rows = read_json(path)
    source = report["source"]
    order = [source["source_group_ids"].index(name) for name in GROUPS]
    points = np.asarray(source["target_positions_m"])[order]
    axes = np.stack([contact_basis(source["target_normals"][i]) for i in order])
    accepted = [r for r in rows if r["accepted"]]
    if (
        len(rows) != info["attempts"]
        or len(accepted) != info["accepted"]
        or not accepted
        or not np.allclose([x["time"] for x in rows], np.arange(2.0, 8.0, 0.01), rtol=0, atol=1.0e-8)
    ):
        raise ValueError("Invalid allocation coverage")
    if any(
        r["status"] not in ("Solved", "AlmostSolved") or not 0 <= r["residual"] < 2.0e-5 for r in accepted
    ):
        raise ValueError("Unverified commands")
    w = np.asarray([r["local"] for r in accepted])
    active = np.asarray([r["active"] for r in accepted])
    if not np.array_equal(active, [[True, True, r["time"] < 6.0] for r in accepted]):
        raise ValueError("Unexpected release schedule")
    moment = np.einsum("ijk,nik->nij", axes, w[:, :, :3])
    force = np.einsum("ijk,nik->nij", axes, w[:, :, 3:])
    achieved = np.c_[(moment + np.cross(points, force)).sum(axis=1), force.sum(axis=1)]
    error = abs(achieved - [r["rhs"] for r in accepted])
    if (
        not np.isfinite(error).all()
        or np.max(error) >= 2.0e-5
        or np.max(abs(w[~active]), initial=0.0) >= 2.0e-5
    ):
        raise ValueError("Invalid recorded reaction balance")
    return dict(
        attempts=len(rows),
        accepted=len(accepted),
        max_balance_error=float(error.max()),
        allocation_p95_ms=float(np.percentile([r["wall_time_s"] for r in rows], 95) * 1000),
    )


def audit(root, mode):
    folder, report, spec, pulse, bounds = load_case(mode)
    first = None
    result = {}
    for variant in ("original", "eigen"):
        path = root / mode / variant
        r = read_json(path / "result.json")
        trace = ExecutionTrace.load(path / "execution.npz")
        same(
            trace.metadata,
            r,
            (
                "plan_id",
                "compiled_model_sha256",
                "scene_sha256",
                "case_id",
                "guard",
                "plant",
                "external_disturbances",
            ),
        )
        if (
            trace.metadata["object_pose_prescribed"]
            or trace.metadata["mobile_base_pose_prescribed"]
            or r["attachments"]
            or r["plant"] != spec["plants"]["mass"]
            or r["guard"] != spec["control"]["guard"]
            or r["external_disturbances"] != json.loads(json.dumps([pulse.to_dict()]))
            or r["duration_s"] != 8.0
            or not np.isfinite(trace.torque).all()
        ):
            raise ValueError("Mismatched lift task")
        score = dict(
            execution_sha256=digest(path / "execution.npz"),
            passed=r["execution_passed"],
            final_position_mm=1000 * r["keyframe_errors_m_rad"][-1][0],
            final_rotation_mrad=1000 * r["keyframe_errors_m_rad"][-1][1],
            min_effort_margin=r["min_effort_margin"],
            hits=sum(r["joint_check"]["saturated_samples"]),
        )
        if first is None:
            first, reference = r, trace
        else:
            same(
                first,
                r,
                (
                    "plan_id",
                    "initial_pose_sha256",
                    "compiled_model_sha256",
                    "actuator_modes",
                    "timestep",
                    "external_disturbances",
                    "admittance_time_constant_s",
                ),
            )
            if not np.array_equal(reference.time, trace.time) or not np.array_equal(
                reference.torque[reference.time[:-1] < 2.0], trace.torque[trace.time[:-1] < 2.0]
            ):
                raise ValueError("Unmatched pre-allocation history")
            same(trace.metadata, r, ("online_allocation",))
            score.update(check_requests(path / "allocation.json", report, r["online_allocation"]))
        result[variant] = score
    return dict(
        mode=mode,
        plan_sha256=digest(folder / "planning.json"),
        pulse=pulse.to_dict(),
        bounds_N=bounds,
        results=result,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("mode", choices=("on", "off"))
    cli.add_argument("--run", choices=("original", "eigen"))
    args = cli.parse_args()
    if args.run:
        execute(args.root, args.mode, args.run)
    else:
        write_json(args.root / args.mode / "audit.json", audit(args.root, args.mode))
