"""Paired, drift-corrected responses from the initial loaded MuJoCo dwell."""

import argparse
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from benchmark_source_transfer import control_variant, recorded
from replay_sequence import check_update, dwell_pulses
from report_sequences import CASES, digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_assessment import (
    measured_contact_flags,
    planned_normal_reactions,
)
from contact_transfer.full_execution import FullEpisode, native_controller_scene
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_scene import build_scene
from contact_transfer.full_trajectory import phase_mode
from contact_transfer.full_validation import validate_interval
from contact_transfer.perturbations import WrenchSchedule

DIRECTIONS = {
    "original": [1, -2, 1],
    **{
        sign + axis: (factor * np.eye(3, dtype=int)[i]).tolist()
        for sign, factor in (("+", 1), ("-", -1))
        for i, axis in enumerate("xyz")
    },
}


def difference(unforced, forced):
    """Synchronous poses in world xyz, xyzw. Rotation errors are geodesic."""
    if unforced.shape != forced.shape or unforced.ndim != 2 or unforced.shape[1] != 7 or not len(unforced):
        raise ValueError("Expected matching sampled poses")
    for values in (unforced, forced):
        if not np.isfinite(values).all() or not np.allclose(
            np.linalg.norm(values[:, 3:], axis=1), 1, atol=1e-6, rtol=0
        ):
            raise ValueError("Expected finite poses and unit quaternions")
    dist = np.linalg.norm(forced[:, :3] - unforced[:, :3], axis=1)
    angle = (Rotation.from_quat(unforced[:, 3:]).inv() * Rotation.from_quat(forced[:, 3:])).magnitude()
    return dict(
        peak_m=float(dist.max()),
        peak_rad=float(angle.max()),
        end_m=float(dist[-1]),
        end_rad=float(angle[-1]),
    )


def load_episode(keys_root, task, mode, folder, tmp):
    problem, keys, _, contacts, _ = recorded(keys_root, task, mode, tmp)
    plan = read_json(folder / "planning.json")
    if not (
        plan["task"] == task
        and plan["strict"]
        and plan["planned"]
        and plan["tolerance"] == 1e-6
        and plan["independent_tolerance"] == 2e-5
        and plan["acceptance"] == 2e-6
        and len(keys) == CASES[task] + 1
        and [r["index"] for r in plan["intervals"]] == list(range(len(keys) - 1))
    ):
        raise ValueError("Complete strict plan required")
    motion = []
    for i, row in enumerate(plan["intervals"]):
        path = folder / f"interval{i}.npz"
        boundary = sha256(np.stack([keys[i].q, keys[i + 1].q]).astype("<f8").tobytes()).hexdigest()
        if (
            not row["passed"]
            or row["endpoints_sha256"] != boundary
            or digest(path) != row["solution_sha256"]
        ):
            raise ValueError("Mismatched motion or endpoint")
        sol = load_interval(path, boundary)
        check_update(plan, row, sol)
        if not validate_interval(problem, sol, contacts[i], audit_work=True)["passed"]:
            raise ValueError("Motion failed the independent check")
        motion.append(sol)
    return FullEpisode(
        problem, keys, motion, contacts, torque_integration="pmi_root_eigen", release_duration_s=0.12
    ), plan


def response(ep, scene, common):
    problem = ep.problem
    case, plan = ep.identity()
    radius = ep.keyframes[0].rho
    baseline = dwell_pulses(ep, DIRECTIONS["original"], radius=common)
    onset = baseline[0].start
    end = onset + baseline[0].duration
    dt = problem.case.data["simulation"]["timestep"]
    stop = end + 0.5
    if stop > ep.preparation + sum(ep.trajectories[0].dt) or not np.allclose(
        np.rint(np.array([onset, end, stop]) / dt) * dt, [onset, end, stop], rtol=0, atol=1e-9
    ):
        raise ValueError("Window must fit in the loaded dwell on the native clock")
    i, j, n = np.rint(np.array([onset, end, stop]) / dt).astype(int)
    report = dict(
        case_id=case,
        plan_id=plan,
        rho=radius,
        common_radius=common,
        dt=dt,
        start_s=onset,
        end_s=end,
        stop_s=stop,
        fraction=problem.task_definition.configuration.disturbance.validation_fraction,
        trials={},
    )
    effort = np.concatenate([r.effort for r in problem.full_robots])
    active = effort > 0
    for name, direction in {"no_pulse": None, **DIRECTIONS}.items():
        controller, simulator, _ = native_controller_scene(ep, scene)
        pulses = [] if direction is None else dwell_pulses(ep, direction, radius=common)
        schedule = WrenchSchedule(pulses)
        trace = simulator.run(
            controller,
            controller.reference,
            stop,
            initial_q=controller.reference(0)[0],
            case_id=case,
            plan_id=plan,
            external_forces=schedule,
        )
        if (
            len(trace.time) != n + 1
            or not np.allclose(trace.time, np.arange(n + 1) * dt, atol=1e-8, rtol=0)
            or trace.metadata["pose_convention"] != "world_xyz_xyzw"
            or not np.isfinite(trace.torque).all()
        ):
            raise ValueError("Invalid trace")
        if direction is None:
            # All paired trials must begin with the same unloaded controller state.
            free = trace
            required = []
            for a, (f, c) in enumerate(
                zip(problem.task_definition.features, problem.hardware_capabilities, strict=True)
            ):
                holding = ep.attached(a, onset) and phase_mode(ep.keyframes[0].phase, f) == "holding"
                mask = np.full(n - i, holding, dtype=bool)
                if c.kind == "P":
                    mask &= planned_normal_reactions(ep, f.id, trace.time[i:n]) > 0.1
                required.append(mask)
            required = np.asarray(required).T
            report["required_loaded_samples"] = required.sum(axis=0).tolist()
            report["bodies"] = free.metadata["object_names"]
            report["engine_version"] = free.metadata["engine_version"]
            report["compiled_model_sha256"] = free.metadata["compiled_model_sha256"]
        if (
            trace.metadata["compiled_model_sha256"] != report["compiled_model_sha256"]
            or not np.array_equal(free.time, trace.time)
            or not np.array_equal(trace.object_pose[: i + 1], free.object_pose[: i + 1])
            or not np.array_equal(trace.q[: i + 1], free.q[: i + 1])
            or not np.array_equal(trace.torque[:i], free.torque[:i])
        ):
            raise ValueError("Control and disturbed runs differ before onset")
        present = measured_contact_flags(ep, trace, scene)[i:n]
        displacement = {}
        for pulse in baseline:
            index = report["bodies"].index(pulse.body)
            a, b = free.object_pose[:, index], trace.object_pose[:, index]
            displacement[pulse.body] = dict(
                pulse=difference(a[i : j + 1], b[i : j + 1]),
                recovery=difference(a[j : n + 1], b[j : n + 1]),
            )
        report["trials"][name] = dict(
            direction=direction,
            pulses=schedule.to_list(),
            min_torque_margin_Nm=float(np.min(effort[active] - abs(trace.torque[:, active]))),
            missing_loaded_samples=(~present & required).sum(axis=0).tolist(),
            response=displacement,
        )
        print(name, report["trials"][name]["missing_loaded_samples"], flush=True)
    return report


def run(root, task, mode, folder, output, *, point_control=None):
    common = min(read_json(root / task / m / "keys/keys.json")[0]["rho"] for m in ("on", "off"))
    with TemporaryDirectory() as tmp:
        ep, plan = load_episode(root, task, mode, folder, Path(tmp) / "model")
        control_variant(ep.problem, point_control)
        scene = build_scene(
            ep.problem,
            Path(tmp) / "scene.xml",
            timestep=ep.problem.case.data["simulation"]["timestep"],
            contacts_enabled=True,
        )
        result = response(ep, scene, common)
        if point_control is not None:
            policy = ep.problem.task_definition.configuration.execution
            result["point_control"] = dict(
                point_force_filter_s=policy.point_force_filter_s, force_k=policy.force_k
            )
        result.update(
            task=task, source=mode, backend=plan["backend"], plan_sha256=digest(folder / "planning.json")
        )
        write_json(output, result)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("keys_root", type=Path)
    cli.add_argument("task", choices=("panel", "box", "assembly"))
    cli.add_argument("mode", choices=("on", "off"))
    cli.add_argument("final", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--point-control", nargs=2, type=float, metavar=("FILTER_SECONDS", "FORCE_K"))
    args = cli.parse_args()
    run(args.keys_root, args.task, args.mode, args.final, args.output, point_control=args.point_control)
