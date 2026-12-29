"""Re-optimize a configured workcell and audit all intervals and native contacts.

Here a single tool per slot and the slot order define the experimental treatment.
Use run_full_scenarios.py for the full assignment and contact-type search.
"""

import argparse
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import perf_counter, process_time

import numpy as np
from benchmark_sequence import DEFAULT_ROOT, parse_args, solve_intervals
from benchmark_source_transfer import environment, reference_seeds
from benchmark_strict_pmi import PROTOCOL, sequence_args
from export_full_recording import load_recorded_plan
from report_sequences import read_json

from contact_transfer.conic_backends import ConicSettings
from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import FullEpisode, run_full_episode
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_recording import load_interval, save_key, write_json
from contact_transfer.full_scenario import FullProblem, FullTask, polish_keyframe
from contact_transfer.full_scene import build_scene
from contact_transfer.full_trajectory import initial_interval, interval_contacts
from contact_transfer.full_validation import (
    Geometry,
    validate_interval,
    validate_keyframe,
)
from contact_transfer.optimization import SolverSettings


def setup(cell, task, out):
    root = DEFAULT_ROOT / task / "full"
    definition = FullTask.load(
        task, out / "task", workcell=cell, configuration=root / "resolved-task-configuration.json"
    )
    cfg = definition.configuration
    # Same source settings and target profiles as the paired source study.
    definition.configuration = replace(cfg, source=replace(cfg.source, geometry_weight=1000.0))
    slots = definition.workcell.slots
    if any(len(s["tools"]) != 1 for s in slots):
        raise ValueError("Choose one tool per slot for the fixed hardware comparison")
    selection = read_json(root / "result.json")["selection"]
    name = (
        "".join(selection["selected_types"]) + "_" + "".join(map(str, selection["selected_assignment"]))
    )
    manifest = read_json(root / "planning" / name / "planning-manifest.json")
    return FullProblem.create(
        definition,
        out / "build",
        [s["tools"][0] for s in slots],
        source_settings=SolverSettings(**manifest["source_settings"])
        if manifest.get("source_settings")
        else None,
        conic_settings=ConicSettings(**manifest["conic_settings"])
        if manifest.get("conic_settings")
        else None,
    )


def realize_fixed_sites(p, env, anchors):
    """Keep material points from a supplied contraction and solve for this robot.

    The certificate applies only to the specified sites. This is an explicit
    experimental condition and cannot be selected by the optimizer on failure.
    """
    from contact_transfer.contacts import SurfacePatch, contact_basis
    from contact_transfer.full_scenario import numerical_pose_ik, point_pose_ik
    from contact_transfer.full_static import fixed_geometry_keyframe
    from contact_transfer.paper_keyframe import Interface

    task = p.task_definition
    goal = task.keyframes[0]
    if (
        goal["phase"] != "hold"
        or anchors.shape != (len(task.features), 3)
        or not np.isfinite(anchors).all()
    ):
        raise ValueError("Expected one finite material site per initially held group")
    prior = p.source(goal)
    qo = goal["object_q"]
    initial = []
    refs = []
    interfaces = []
    for i, (f, r, cap, frame, spec, pos, n) in enumerate(
        zip(
            task.features,
            p.robots,
            p.capabilities,
            p.frames,
            p.specs,
            prior["positions"],
            prior["normals"],
        )
    ):
        point = f.surface if cap.kind == "G" else anchors[i]
        if (
            cap.kind == "P"
            and np.linalg.norm(point - np.asarray(pos))
            > task.configuration.target.position_radius_m + 1e-8
        ):
            raise ValueError("Site outside target region")
        if cap.kind == "P":
            delta = contact_basis(n).T @ (point - np.asarray(pos))
            if (
                abs(delta[2]) > 2e-6
                or np.max(np.abs(delta[:2]))
                > task.configuration.target.first_point_patch_half_size_m + 2e-6
            ):
                raise ValueError("Site outside the original surface patch")
        patch = SurfacePatch.fixed(point, n)
        interfaces.append(Interface(f.id, i, frame, f.frame, patch, cap, np.array(pos), contact_basis(n)))
        T = task.object.fk(qo, f.frame)
        target = T.copy()
        target[:3, 3] += T[:3, :3] @ point
        target[:3, :3] = T[:3, :3] @ contact_basis(n) @ np.diag([1.0, -1.0, -1.0])
        seed = spec["q_initial"]
        fit = (
            point_pose_ik(r, frame, target[:3, 3], T[:3, :3] @ n, seed)
            if cap.kind == "P"
            else numerical_pose_ik(r, frame, target, seed)
        )
        initial.extend(fit)
        refs.extend(seed)
    key = fixed_geometry_keyframe(
        p,
        np.r_[initial, qo],
        interfaces,
        prior,
        env,
        scenario_solver_settings().for_target(),
        q_reference=np.r_[refs, qo],
    )
    if key is None:
        raise RuntimeError("Could not certify fixed site")
    key.phase = goal["phase"]
    key.interfaces = interfaces
    key.retreat_m = 0.0
    key.source = prior["record"]
    key.posture_reference = np.array(refs)
    key.target_provenance = {
        "method": "fixed_site_IK_and_margin_SOCP",
        "scope": "prescribed contracted material sites",
    }
    return key


def keyframes(p, out, material_key=None):
    geometry = Geometry(p, build_scene(p, out / "scene.xml"))
    results = []
    keys = []
    settings = scenario_solver_settings()
    for k in range(len(p.task_definition.keyframes)):
        start = process_time()
        env = environment(p, k)
        if k == 0 and material_key is not None:
            with np.load(material_key, allow_pickle=False) as archive:
                key = realize_fixed_sites(p, env, archive["positions"])
        else:
            key = p.keyframe(k, keys[-1] if keys else None, environment=env, settings=settings)
        key = polish_keyframe(p, key, env)
        check = validate_keyframe(p, key, env)
        collisions = geometry.discover([key.q])
        results.append(
            dict(index=k, cpu_s=process_time() - start, rho=key.rho, check=check, collisions=collisions)
        )
        write_json(out / "keys.json", results)
        if not check["passed"] or collisions:
            raise RuntimeError(f"Unverified keyframe {k}")
        save_key(out / f"key{k}.npz", key, f"{p.task_definition.workcell.identity}/{k}")
        keys.append(key)
    return keys


def seed_data(p, keys, method, out):
    task = p.task_definition.id
    if method == "archived":
        old, original, *_ = load_recorded_plan(
            DEFAULT_ROOT, task, model_directory=out / "initializer" / "models"
        )
        if p.types != old.types or any(
            a.joint_names != b.joint_names or not np.allclose(a.base_pose, b.base_pose)
            for a, b in zip(p.robots, old.robots)
        ):
            raise ValueError("Archived seed requires matching joint names, tools and bases")
        return reference_seeds(p, task, original, keys)
    # Import the study grid only. No joint, velocity, force or torque
    # witness from another embodiment is used to initialize a new chain.
    reference = PROTOCOL.parent / "data" / task / "after" / "ci-ddp-merit"
    seeds = []
    contacts = []
    for k, row in enumerate(read_json(reference / "planning.json")["intervals"]):
        cs = interval_contacts(p, k, keys[k], row["steps"])
        contacts.append(cs)
        if row["method"] == "motion_cost":
            seed = initial_interval(p, k, keys[k], keys[k + 1], row["steps"], row["duration_s"], cs)
        else:
            # Condensed dwell/retreat ignores the seed and solves afresh.
            from types import SimpleNamespace

            seed = SimpleNamespace(
                objective_mode=row["method"], dt=np.full(row["steps"], row["duration_s"] / row["steps"])
            )
        seeds.append(seed)
    return p, keys, seeds, contacts, None


def archived_retry(p, keys, missing, out):
    """A prior solution is a guess only. Solve against the new endpoints."""
    task = p.task_definition.id
    root = PROTOCOL.parent.parent / "pmi-recovery" / task / "on" / "ipopt" / "final"
    if not (root / "planning.json").is_file():
        return {}
    seeds = []
    contacts = []
    for k, row in enumerate(read_json(root / "planning.json")["intervals"]):
        a = load_interval(root / f"interval{k}.npz", row["endpoints_sha256"])
        w = np.linspace(0.0, 1.0, len(a.q))
        w = w * w * (3 - 2 * w)
        a.q += np.outer(1 - w, keys[k].q - a.q[0]) + np.outer(w, keys[k + 1].q - a.q[-1])
        a.q[[0, -1]] = np.stack([keys[k].q, keys[k + 1].q])
        seeds.append(a)
        contacts.append(interval_contacts(p, k, keys[k], len(a.dt)))
    folder = out / "retry"
    args = parse_args(
        sequence_args(
            task, "ipopt", folder, indices=missing, work_form="bounded", small_barrier=True, iterations=85
        )
    )
    args.verbose = False
    records = {}
    for row in solve_intervals(args, recorded=(p, keys, seeds, contacts, None)):
        if "index" in row and row["passed"]:
            records[row["index"]] = folder / f"interval{row['index']}.npz"
    return records


def optimize(p, keys, method, out, grids=None):
    data = seed_data(p, keys, method, out)
    grids = dict(grids or {})
    if any(
        not 0 <= k < len(keys) - 1 or n < 2 or data[2][k].objective_mode != "motion_cost"
        for k, n in grids.items()
    ):
        raise ValueError("Specify a motion interval and at least two steps")
    task = p.task_definition.id
    records = {}
    for i, batch in enumerate(read_json(PROTOCOL)[task]["batches"]):
        folder = out / f"batch{i}"
        opts = {k: v for k, v in batch.items() if k not in ("predictor", "predictor_iterations")}
        opts["indices"] = [k for k in opts["indices"] if k not in grids]
        if not opts["indices"]:
            continue
        args = parse_args(sequence_args(task, "ipopt", folder, **opts))
        args.verbose = False
        for row in solve_intervals(args, recorded=data):
            if "index" in row and row["passed"]:
                k = row["index"]
                records[k] = folder / f"interval{k}.npz"
    for k, steps in grids.items():
        records[k] = solve_grid(p, keys, k, steps, out, predictor=30)
    missing = sorted(set(range(len(keys) - 1)) - records.keys())
    if missing and method == "archived":
        records.update(archived_retry(p, keys, missing, out))
    if missing and method == "smooth":
        for k in missing:
            if data[2][k].objective_mode == "motion_cost":
                records[k] = solve_grid(p, keys, k, len(data[2][k].dt), out)
    return records


def refine(p, keys, path, k, out):
    with np.load(path, allow_pickle=False) as a:
        steps = 2 * len(a["dt"])
    return solve_grid(p, keys, k, steps, out)


def solve_grid(p, keys, k, steps, out, *, predictor=0):
    task = p.task_definition
    left, right = keys[k : k + 2]
    cs = interval_contacts(p, k, left, steps)
    dt = task.keyframes[k + 1]["time"] - task.keyframes[k]["time"]
    seed = initial_interval(p, k, left, right, steps, dt, cs)
    folder = out / f"refine{k}-{steps}"
    args = parse_args(
        sequence_args(
            task.id,
            "ipopt",
            folder,
            indices=[k],
            iterations=130 if predictor else 125,
            ipopt_predictor_iterations=predictor,
            work_form="bounded",
            integration_scale=100.0,
        )
    )
    args.verbose = False
    seeds = [None] * (len(keys) - 1)
    contacts = seeds.copy()
    seeds[k], contacts[k] = seed, cs
    rows = list(solve_intervals(args, recorded=(p, keys, seeds, contacts, None)))
    if not rows[0]["passed"]:
        raise RuntimeError("Refined transition failed")
    return folder / f"interval{k}.npz"


def execute(p, keys, records, out, point_reference="site"):
    motion = []
    contacts = []
    for k, (l, r) in enumerate(zip(keys, keys[1:])):
        identity = sha256(np.stack([l.q, r.q]).astype("<f8").tobytes()).hexdigest()
        a = load_interval(records[k], identity)
        cs = interval_contacts(p, k, l, len(a.dt))
        if not validate_interval(p, a, cs, audit_work=True)["passed"]:
            raise RuntimeError(f"Invalid dynamics at interval {k}")
        motion.append(a)
        contacts.append(cs)
    episode = FullEpisode(
        p,
        keys,
        motion,
        contacts,
        torque_integration="pmi_root_eigen",
        release_duration_s=0.12,
        point_reference=point_reference,
    )
    trace, controller, scene, geometry = run_full_episode(episode, out / "native")
    result = assess(episode, trace, controller, scene, geometry=geometry)
    write_json(out / "report.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workcell", type=Path, required=True)
    parser.add_argument("--task", choices=["panel", "box", "assembly"], required=True)
    parser.add_argument("--seed", choices=["smooth", "archived"], default="smooth")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--material-key", type=Path, help="Use the supplied key0.npz point coordinates as fixed inputs"
    )
    parser.add_argument(
        "--refine",
        type=int,
        action="append",
        default=[],
        help="Interval index for a fresh doubled-grid solve",
    )
    parser.add_argument(
        "--grid",
        type=int,
        nargs=2,
        action="append",
        default=[],
        metavar=("INTERVAL", "STEPS"),
        help="Override a motion grid and use 30 predictor iterations before strict refinement",
    )
    parser.add_argument(
        "--point-reference",
        choices=["site", "center"],
        default="site",
        help="Keep the tool axis and tip, or constrain the sphere center between nodes",
    )
    args = parser.parse_args()
    if (
        len(dict(args.grid)) != len(args.grid)
        or len(set(args.refine)) != len(args.refine)
        or set(dict(args.grid)) & set(args.refine)
    ):
        parser.error("Choose a single grid option per interval")
    out = args.output
    out.mkdir(exist_ok=False, parents=True)
    start = perf_counter()
    summary = dict(task=args.task, seed=args.seed, execution_passed=False, execution_attempted=False)
    try:
        p = setup(args.workcell, args.task, out)
        summary.update(workcell_sha256=p.task_definition.workcell.identity, arms=p.specs)
        if args.material_key is not None:
            summary["fixed_sites_sha256"] = sha256(args.material_key.read_bytes()).hexdigest()
        keys = keyframes(p, out, args.material_key)
        summary["verified_keys"] = len(keys)
        summary.update(grid=args.grid, refine=args.refine, point_reference=args.point_reference)
        records = optimize(p, keys, args.seed, out, args.grid)
        for k in args.refine:
            if k not in records:
                raise ValueError("Refine an already accepted interval")
            records[k] = refine(p, keys, records[k], k, out)
        summary["verified_intervals"] = sorted(records)
        if set(records) != set(range(len(keys) - 1)):
            raise RuntimeError("Incomplete transition coverage")
        summary["execution_attempted"] = True
        result = execute(p, keys, records, out, args.point_reference)
        summary["execution_passed"] = result["execution_passed"]
    finally:
        summary["elapsed_s"] = perf_counter() - start
        write_json(out / "summary.json", summary)
    return 0 if summary["execution_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
