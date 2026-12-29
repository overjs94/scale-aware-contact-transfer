"""Paired 1 ms MuJoCo tests inside the common first-key box. No object state replay."""

import argparse
import hashlib
from pathlib import Path

import numpy as np
from benchmark_dwell_response import difference
from measure_point_loads import force_on
from replay_separation import prepare_panel
from report_sequences import digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_assessment import (
    measured_contact_flags,
    planned_normal_reactions,
)
from contact_transfer.full_execution import native_controller_scene
from contact_transfer.full_recording import write_json
from contact_transfer.full_scene import build_scene
from contact_transfer.perturbations import WrenchPulse, WrenchSchedule


def make_pulse(design, case, body):
    key = design["keys"]["on"]
    if key["pose"] != design["keys"]["off"]["pose"] or key["scale"] != design["keys"]["off"]["scale"]:
        raise ValueError("Mismatched disturbance coordinates")
    common = min(k["rho"] for k in design["keys"].values())
    direction = np.asarray(case["u"], float)
    if (
        common != design["common_radius"]
        or direction.shape != (6,)
        or not np.isfinite(direction).all()
        or np.max(abs(direction)) > 1
        or not 0 < case["fraction"] <= 1
    ):
        raise ValueError("Outside the common wrench box")
    R = Rotation.from_quat(key["pose"][3:])
    w = direction * common * case["fraction"] * np.asarray(key["scale"])
    m, f = R.apply(w.reshape(2, 3))
    return WrenchPulse(body, case["start"], case["duration"], tuple(f), moment_world_Nm=tuple(m))


def utilization(rot, clock, pulse, scales, common, extra_weight, com):
    weights = np.array([pulse.scale(t) for t in clock])[:, None]
    extra = rot.inv().apply(extra_weight)
    moment = rot.inv().apply(pulse.moment_world_Nm) * weights + np.cross(com, extra)
    force = rot.inv().apply(pulse.force_world_N) * weights + extra
    axes = np.max(abs(np.column_stack((moment, force)) / (np.asarray(scales) * common)), axis=0)
    if not np.isfinite(axes).all() or max(axes) > 1 + 1e-10:
        raise ValueError(f"Measured pose left the shared static wrench box: {axes}")
    return axes.tolist()


def trace_hash(trace, stop):
    h = hashlib.sha256()
    for name in ("time", "q", "torque", "object_pose"):
        h.update(np.ascontiguousarray(getattr(trace, name)[:stop], dtype="<f8").tobytes())
    return h.hexdigest()


def trial(ep, scene, design, mode, case, free=None):
    c, sim, audit = native_controller_scene(ep, scene)
    if (
        len(sim.objects) != 1
        or sim.model.opt.timestep != 0.001
        or audit.get("object_equality_constraints_used", 0)
    ):
        raise ValueError("Expected a single free target")
    body = sim.objects[0]
    model = sim.model
    mass = float(model.body_mass[body])
    scale = case["mass"]
    if scale != 1:
        model.body_mass[body] *= scale
        model.body_inertia[body] *= scale
        sim.mj.mj_setConst(model, sim.data)
    pulse = make_pulse(design, case, sim.object_names[0])
    if (
        ep.preparation + sum(ep.trajectories[0].dt) < 3.9
        or pulse.start < 2.1
        or pulse.start + pulse.duration > 3.9
    ):
        raise ValueError("Outside the certified stationary plan segment")
    case_id, plan_id = ep.identity()
    schedule = WrenchSchedule([pulse] if free is not None else [])
    trace = sim.run(
        c,
        c.reference,
        3.9,
        initial_q=c.reference(0)[0],
        case_id=case_id,
        plan_id=plan_id,
        external_forces=schedule,
    )
    if free is None:
        return trace
    i = round(pulse.start * 1000)
    a, b = 2100, 3900
    if trace.metadata["compiled_model_sha256"] != free.metadata["compiled_model_sha256"] or trace_hash(
        free, i
    ) != trace_hash(trace, i):
        raise ValueError("Unmatched no-pulse prefix")
    key = design["keys"][mode]
    clock = trace.time
    pose = trace.object_pose[:, 0]
    rot = Rotation.from_quat(pose[:, 3:])
    axes = utilization(
        rot,
        clock,
        pulse,
        key["scale"],
        design["common_radius"],
        (scale - 1) * mass * model.opt.gravity,
        model.body_ipos[body],
    )
    errors = difference(np.broadcast_to(key["pose"], pose[a:].shape).copy(), pose[a:])
    delta = difference(free.object_pose[i:, 0], pose[i:])
    flags = measured_contact_flags(ep, trace, scene)
    failures = 0
    lowest = 1.0
    absent = 0
    min_slack = []
    geoms = np.unique(trace.contact_pair)
    for j, (f, spec, cap) in enumerate(
        zip(
            ep.problem.task_definition.features,
            ep.problem.specs,
            ep.problem.hardware_capabilities,
            strict=True,
        )
    ):
        if cap.kind != "P" or not ep.attached(j, pulse.start):
            raise ValueError("Expected three loaded points")
        loaded = planned_normal_reactions(ep, f.id, clock[a:b]) > 0.1
        if not loaded.all():
            raise ValueError("Incomplete load during dwell")
        lowest = min(lowest, float(flags[a:b, j].mean()))
        absent += int(sum(~flags[a:b, j]))
        names = [g for g in geoms if g.startswith(spec["id"] + "_")]
        world = force_on(trace, names, scene.allowed_by_group[f.id])
        tangents = rot.inv().apply(world)[a:b] @ ep.keyframes[0].rotations[j]
        normal = tangents[:, 2]
        slack = np.minimum(
            np.minimum(normal, cap.normal_max - normal),
            cap.mu * normal - np.linalg.norm(tangents[:, :2], axis=1),
        )
        failures += int(sum(slack < -2e-5))
        min_slack.append(float(min(slack)))
    limit = np.concatenate([r.effort for r in c.robots])
    headroom = limit[None, limit > 0] - abs(trace.torque[:, limit > 0])
    hits = int(np.count_nonzero(headroom <= 1e-8))
    valid = (
        errors["peak_m"] <= 0.008
        and errors["peak_rad"] <= 0.06
        and lowest >= 0.99
        and hits == 0
        and failures == 0
    )
    return dict(
        name=case["name"],
        mode=mode,
        plan_id=plan_id,
        model_sha256=trace.metadata["compiled_model_sha256"],
        sample_sha256=trace_hash(trace, len(clock)),
        prefix_sha256=trace_hash(trace, i),
        mass_kg=float(model.body_mass[body]),
        pulse=pulse.to_dict(),
        component_utilization=axes,
        peak_utilization=max(axes),
        response=delta,
        absolute=errors,
        missed=absent,
        minimum_retention=lowest,
        force_violations=failures,
        friction_slack_N=min_slack,
        saturations=hits,
        min_torque_margin_Nm=float(headroom.min()),
        allocation_rejections=sum(not r["accepted"] for r in c.allocation_logs),
        updates=len(c.allocation_logs),
        response_ticks=sum(any(r["separation_N"]) for r in c.logs),
        dwell_passed=bool(valid),
        continuous_contact=absent == 0,
    )


def run(root, design_path, mode, method, out, worker, workers):
    design = read_json(design_path)
    if not 0 <= worker < workers:
        raise ValueError("Invalid shard")
    ep = prepare_panel(root, mode, method, out, 1500.0)
    key = design["keys"][mode]
    if (
        digest(root / "panel" / mode / "keys/key0.npz") != key["key_sha256"]
        or ep.keyframes[0].rho != key["rho"]
        or not np.array_equal(np.diag(ep.problem.task_load(np.asarray(key["pose"])).D), key["scale"])
    ):
        raise ValueError("Different realization or task scale")
    scene = build_scene(ep.problem, out / "scene.xml", timestep=0.001, contacts_enabled=True)
    zero = {}
    for case in design["cases"][worker::workers]:
        if case["mass"] not in zero:
            zero[case["mass"]] = trial(ep, scene, design, mode, case)
        row = trial(ep, scene, design, mode, case, zero[case["mass"]])
        write_json(out / (case["name"] + ".json"), row)
        print(
            case["name"],
            row["dwell_passed"],
            row["missed"],
            row["force_violations"],
            row["allocation_rejections"],
            flush=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("design_path", type=Path)
    parser.add_argument("mode", choices=["on", "off"])
    parser.add_argument("method", choices=["ipopt", "ci-ddp-merit"])
    parser.add_argument("out", type=Path)
    parser.add_argument("--worker", type=int, default=0)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    run(**vars(args))
