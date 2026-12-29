"""Check a published workcell record against current mechanics before re-execution."""

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np
from benchmark_workcell import environment, setup
from report_sequences import read_json

from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import FullEpisode, run_full_episode
from contact_transfer.full_recording import load_interval, load_key, write_json
from contact_transfer.full_scene import build_scene
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.full_validation import (
    Geometry,
    validate_interval,
    validate_keyframe,
)

ROOT = Path("docs/validation/workcells")


def read_plan(name, task, out, *, point_reference=None, fixed_path=False):
    folder = ROOT / name / task
    cell = Path("configs/workcells") / f"{name}.json"
    record = read_json(ROOT / f"{name}-{task}.json")
    diagnostic = record.get("fixed_path_diagnostic") if fixed_path else None
    if fixed_path and diagnostic is None:
        raise ValueError("No fixed path comparison for this workcell")
    if (not record["plan_complete"] and not diagnostic) or record["configuration_sha256"] != sha256(
        cell.read_bytes()
    ).hexdigest():
        raise ValueError("Incomplete record or changed workcell")
    if point_reference is None:
        point_reference = (diagnostic or record)["point_reference"]
    if record["task"] != task or record["configuration"] != name:
        raise ValueError("Wrong workcell record")
    p = setup(cell, task, out)
    if record["workcell_sha256"] != p.task_definition.workcell.identity:
        raise ValueError("Changed station URDF or controller")
    geometry = Geometry(p, build_scene(p, out / "audit.xml"))
    keys = []
    sols = []
    contacts = []

    def checked(path, expected):
        if sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError("Changed planning evidence")
        return path

    for k, goal in enumerate(p.task_definition.keyframes):
        row = record["keyframes"][k]
        path = checked(folder / f"key{k}.npz", row["file_sha256"])
        key = load_key(path, row["file_identity"])
        if (
            not np.isfinite(key.q).all()
            or key.phase != goal["phase"]
            or np.max(abs(key.q[p.system.object_q] - goal["object_q"])) > 2e-5
            or not validate_keyframe(p, key, environment(p, k))["passed"]
            or geometry.discover([key.q])
        ):
            raise ValueError(f"Keyframe {k} no longer valid")
        keys.append(key)
    for k, (left, right) in enumerate(zip(keys, keys[1:])):
        use_fixed = diagnostic is not None and diagnostic["index"] == k
        row = diagnostic if use_fixed else record["attempts"][record["accepted_intervals"][str(k)]]
        filename = f"fixed-path{k}.npz" if use_fixed else f"interval{k}.npz"
        if (
            point_reference == "plane"
            and "plane_diagnostic" in record
            and k == record["plane_diagnostic"]["index"]
        ):
            row = record["attempts"][record["plane_diagnostic"]["attempt"]]
            filename = f"diagnostic{k}.npz"
        path = checked(folder / filename, row["solution_sha256"])
        a = load_interval(path, row["endpoints_sha256"])
        if (
            row["index"] != k
            or (not use_fixed and not row["passed"])
            or not all(np.isfinite(v).all() for v in (a.q, a.v, a.tau, a.dt, *a.impulses.values()))
            or np.any(a.dt <= 0)
            or np.max(abs(a.q[[0, -1]] - np.stack([left.q, right.q]))) > 2e-5
        ):
            raise ValueError(f"Invalid endpoints at interval {k}")
        cs = interval_contacts(p, k, left, len(a.dt))
        verified = validate_interval(p, a, cs, audit_work=True)["passed"]
        if not verified and not use_fixed:
            raise ValueError(f"Invalid dynamics at interval {k}")
        sols.append(a)
        contacts.append(cs)
    return FullEpisode(
        p,
        keys,
        sols,
        contacts,
        torque_integration="pmi_root_eigen",
        release_duration_s=0.12,
        point_reference=point_reference,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("configuration", choices=["panda", "mixed"])
    parser.add_argument("task", choices=["panel", "box", "assembly"])
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--point-reference",
        choices=["site", "center", "plane"],
        default=None,
        help="Diagnostic plane interpolation is separate from material site validation",
    )
    parser.add_argument(
        "--check-only", action="store_true", help="Audit the plan and reference without simulation"
    )
    parser.add_argument(
        "--fixed-path-diagnostic",
        action="store_true",
        help="Use the explicitly recorded frozen-path interval. This cannot certify the full plan.",
    )
    args = parser.parse_args()
    out = args.output
    out.mkdir(exist_ok=False, parents=True)
    episode = read_plan(
        args.configuration,
        args.task,
        out,
        point_reference=args.point_reference,
        fixed_path=args.fixed_path_diagnostic,
    )
    if args.check_only:
        from contact_transfer.full_execution import reference_geometry

        geometry = reference_geometry(episode, build_scene(episode.problem, out / "scene.xml"))
        geometry.update(
            point_reference=episode.point_reference,
            diagnostic_only=episode.point_reference == "plane" or args.fixed_path_diagnostic,
            sphere_max=episode.sphere_max,
        )
        write_json(out / "geometry.json", geometry)
        return 0 if geometry["passed"] else 1
    trace, controller, scene, geo = run_full_episode(
        episode, out / "native", allow_reduced_baseline=args.fixed_path_diagnostic
    )
    result = assess(episode, trace, controller, scene, geometry=geo)
    if args.fixed_path_diagnostic:
        result.update(diagnostic_only=True, full_plan_validated=False)
    if episode.point_reference == "plane":
        result.update(diagnostic_only=True, material_site_execution_passed=False)
    write_json(out / "report.json", result)
    return 0 if result["execution_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
