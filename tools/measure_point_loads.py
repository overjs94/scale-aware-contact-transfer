"""Recheck point-contact reactions at every native step and export the load transfer."""

import argparse
from pathlib import Path

import numpy as np
from measure_pmi_pulse import reconstruct
from report_sequences import read_json
from scipy.spatial.transform import Rotation

from contact_transfer.full_assessment import frame_index
from contact_transfer.full_recording import write_json
from contact_transfer.full_trajectory import phase_mode


def force_on(trace, target, counterpart):
    """Sum forces on target across contact points, regardless of native geom order."""
    if trace.metadata["contact_wrench_convention"] != "world_moment_force_on_second_geom_at_contact":
        raise ValueError("Unknown contact force convention")
    ticks = np.rint(trace.contact_time / trace.metadata["timestep"]).astype(int)
    out = np.zeros((len(trace.time), 3))
    for side in (0, 1):
        selected = np.isin(trace.contact_pair[:, side], target) & np.isin(
            trace.contact_pair[:, 1 - side], counterpart
        )
        np.add.at(out, ticks[selected], (2 * side - 1) * trace.contact_wrench[selected, 3:])
    if not np.isfinite(out).all():
        raise ValueError("Nonfinite contact force")
    return out


def point_loads(episode, trace, scene, result):
    """Evaluate full-rate forces in the task contact frames. Compare to the original subsample."""
    p = episode.problem
    dt = trace.metadata["timestep"]
    clock = trace.time[:-1]
    coarse = result["sampled_interface_wrench_capability"]
    stride = max(1, round(coarse["sample_dt_s"] / dt))
    if not np.allclose(trace.time, np.arange(len(trace.time)) * dt, atol=1.0e-8, rtol=0):
        raise ValueError("Incomplete native clock")
    # Evaluate the same phase clock as the controller, including nonuniform time grids.
    indices = np.array([episode.phase(t)[:2] for t in clock])
    start = int(np.ceil((episode.preparation + 0.1) / dt))
    objects = sorted({g for group in scene.object_geometries.values() for g in group})
    geoms = np.unique(trace.contact_pair)
    arm_prefixes = tuple(s["id"] + "_" for s in p.specs)
    other = [g for g in geoms if g not in objects and not g.startswith(arm_prefixes)]
    support = force_on(trace, objects, other)[:-1, 2]
    series = {"time_s": clock, "environment_vertical_N": support}
    stats = {}
    for j, (feature, cap, spec) in enumerate(
        zip(p.task_definition.features, p.hardware_capabilities, p.specs, strict=True)
    ):
        if cap.kind != "P":
            continue
        name = feature.id
        tool = [g for g in geoms if g.startswith(spec["id"] + "_")]
        world = force_on(trace, tool, scene.allowed_by_group[name])[:-1]
        frame = frame_index(episode, trace, scene, feature.frame)
        rot = Rotation.from_quat(trace.object_pose[:-1, frame, 3:])
        R = np.stack([key.rotations[j] for key in episode.keyframes])[indices[:, 0]]
        local = np.einsum("nji,nj->ni", R, rot.inv().apply(world))
        n = local[:, 2]
        series[name + "_normal_N"] = n
        residual = np.maximum.reduce(
            [np.zeros_like(n), -n, n - cap.normal_max, np.linalg.norm(local[:, :2], axis=1) - cap.mu * n]
        )
        mask = np.zeros(len(clock), bool)
        for i, contacts in enumerate(episode.contacts_by_interval):
            if phase_mode(episode.keyframes[i].phase, feature) != "holding":
                continue
            contact = next(c for c in contacts if c.name == name)
            mask |= (indices[:, 0] == i) & ~np.isin(indices[:, 1], list(contact.released_steps))
        mask[:start] = False

        def score(selected):
            failed = selected & (residual > 2e-5)
            return dict(
                samples=int(selected.sum()),
                failed_samples=int(failed.sum()),
                maximum_residual=float(np.max(residual[selected], initial=0.0)),
                first_failure_s=float(clock[failed][0]) if failed.any() else None,
            )

        check = score(mask & ((np.arange(len(clock)) - start) % stride == 0))
        ref = coarse["interfaces"][name]
        if any(check[k] != ref[k] for k in ("samples", "failed_samples")) or not np.isclose(
            check["maximum_residual"], ref["maximum_residual"], atol=1.0e-9, rtol=0
        ):
            raise ValueError(f"Point recheck differs from the original sample for {name}")
        stats[name] = score(mask)
    if not stats:
        raise ValueError("Need at least one point contact")
    return stats, series


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    audit = read_json(args.rollout / "audit.json")
    ep, trace, scene, result = reconstruct(args.rollout)
    stats, series = point_loads(ep, trace, scene, result)
    write_json(
        args.output,
        dict(
            plan_id=audit["plan_id"],
            execution_sha256=audit["execution_sha256"],
            sample_dt_s=trace.metadata["timestep"],
            interfaces=stats,
        ),
    )
    if args.csv:
        np.savetxt(
            args.csv,
            np.column_stack(list(series.values())),
            delimiter=",",
            header=",".join(series),
            comments="",
            fmt="%.12g",
        )
