"""Check measured two-pad reactions and finite-patch wrench feasibility at the native clock."""

import argparse
from pathlib import Path

import clarabel
import numpy as np
import scipy.sparse as sp
from measure_pmi_pulse import reconstruct
from report_sequences import digest, read_json
from scipy.spatial.transform import Rotation

from contact_transfer.finger_grasp import _witness_residual
from contact_transfer.full_assessment import frame_index
from contact_transfer.full_recording import write_json
from contact_transfer.full_trajectory import phase_mode


def certify(cap, values, tolerance=1e-7):
    """Reuse only the fixed SOCP structure. Recheck every primal witness independently."""
    B, L, b, C = cap.conic_matrices()
    values = np.asarray(values, float)
    if values.ndim != 2 or values.shape[1] != 6 or not np.isfinite(values).all():
        raise ValueError("Expected finite angular-first interface wrenches")
    A = sp.csc_matrix(np.vstack([B, L, *[-c for c in C]]))
    rhs = np.r_[np.zeros(6), b, np.zeros(3 * len(C))]
    opt = clarabel.DefaultSettings()
    opt.verbose = False
    opt.presolve_enable = False
    opt.tol_feas = opt.tol_gap_abs = opt.tol_gap_rel = 1e-10
    cones = [
        clarabel.ZeroConeT(6),
        clarabel.NonnegativeConeT(len(b)),
        *[clarabel.SecondOrderConeT(3) for _ in C],
    ]
    solver = clarabel.DefaultSolver(sp.eye(24, format="csc") * 1e-6, np.zeros(24), A, rhs, cones, opt)
    for w in values:
        rhs[:6] = w
        solver.update(b=rhs)
        answer = solver.solve()
        residual = _witness_residual(answer.status, np.asarray(answer.x), w, B, L, b, C)
        if residual < tolerance:
            yield True, residual
        else:
            # Keep the original same-tolerance boundary check for rounded measurements.
            checked = cap.check(w, tolerance=tolerance)
            yield checked["feasible"], checked["primal_residual"]


def accumulate(trace, steps, origins, arm_id, allowed):
    """World wrench about each moving interface and compressive load per physical pad."""
    n = len(origins)
    w = np.zeros((n, 6))
    jaw = np.zeros((n, 2))
    pair = trace.contact_pair
    for side in (0, 1):
        mask = np.char.startswith(pair[:, side], arm_id + "_") & np.isin(pair[:, 1 - side], allowed)
        ticks = steps[mask]
        wrench = trace.contact_wrench[mask]
        local = (2 * side - 1) * wrench
        local[:, :3] += np.cross(trace.contact_position[mask] - origins[ticks], local[:, 3:])
        np.add.at(w, ticks, local)
        normal = np.sum(wrench[:, 3:] * trace.contact_normal[mask], axis=1)
        for j, pad in enumerate(("left", "right")):
            selected = np.char.startswith(pair[mask, side], arm_id + "_" + pad + "_pad_collision_")
            np.add.at(jaw[:, j], ticks[selected], normal[selected])
    return w, jaw


def evaluate(rollout):
    ep, trace, scene, result = reconstruct(rollout)
    audit = read_json(rollout / "audit.json")
    dt = trace.metadata["timestep"]
    clock = trace.time
    steps = np.rint(trace.contact_time / dt).astype(int)
    if (
        dt != 0.001
        or not np.allclose(clock, np.arange(len(clock)) * dt, atol=1e-8, rtol=0)
        or (steps < 0).any()
        or (steps >= len(clock)).any()
        or not np.allclose(clock[steps], trace.contact_time, atol=1e-8, rtol=0)
        or trace.metadata["contact_wrench_convention"] != "world_moment_force_on_second_geom_at_contact"
    ):
        raise ValueError("Incorrect clock or contact frame")
    phase = np.array([ep.phase(t)[0] for t in clock])
    start = int(np.ceil((ep.preparation + 0.1) / dt))
    sampled = result["sampled_interface_wrench_capability"]
    stride = round(sampled["sample_dt_s"] / dt)
    problem = ep.problem
    control = rollout / "native/control.json"
    logs = read_json(control)
    if len(logs) != len(clock) - 1 or not np.array_equal([x["time"] for x in logs], clock[:-1]):
        raise ValueError("Incomplete finger logs")
    outcomes = {}
    for a, (f, cap, spec) in enumerate(
        zip(problem.task_definition.features, problem.hardware_capabilities, problem.specs, strict=True)
    ):
        if cap.kind != "G":
            continue
        if not spec.get("gripper_profile"):
            raise ValueError("Expected explicit left and right pad sensors")
        pose = trace.object_pose[:, frame_index(ep, trace, scene, f.frame)]
        R = Rotation.from_quat(pose[:, 3:])
        origin = pose[:, :3] + R.apply(np.stack([k.positions[a] for k in ep.keyframes])[phase])
        basis = R.as_matrix() @ np.stack([k.rotations[a] for k in ep.keyframes])[phase]
        w, jaw = accumulate(trace, steps, origin, spec["id"], scene.allowed_by_group[f.id])
        raw = np.array([r["jaw_force"][a] for r in logs])
        if not np.allclose(raw, jaw[:-1], atol=1e-8, rtol=0):
            raise ValueError("Measured pad force differs from controller sensors")
        active = np.array(
            [
                k >= start
                and ep.attached(a, t)
                and phase_mode(ep.keyframes[phase[k]].phase, f) == "holding"
                for k, t in enumerate(clock)
            ]
        )
        # Contacts include the final observed state. The controller logs only
        # intervals, so a still-loaded terminal state has no extra command.
        holding_ticks = int(active[:-1].sum())
        if holding_ticks != result["required_loaded_contact_samples"][f.id]:
            raise ValueError("Different loaded control interval count")
        indices = np.flatnonzero(active)
        if not len(indices):
            raise ValueError("No loaded gripper samples")
        local = np.einsum("nji,nkj->nki", basis[active], w[active].reshape(-1, 2, 3)).reshape(-1, 6)
        ok, res = map(np.array, zip(*certify(cap, local)))
        coarse = (indices - start) % stride == 0
        ref = sampled["interfaces"][f.id]
        if coarse.sum() != ref["samples"] or (~ok[coarse]).sum() != ref["failed_samples"]:
            raise ValueError("Mismatch against original wrench audit")
        failed = indices[~ok]
        hits = np.any(jaw[:-1] > cap.closing_force_per_finger + 1e-7, axis=1)
        lost = np.any(jaw[active] <= 1e-3, axis=1)
        outcomes[f.id] = dict(
            samples=len(indices),
            holding_ticks=holding_ticks,
            loaded_terminal_state=bool(active[-1]),
            failed_samples=len(failed),
            first_failure_s=float(clock[failed[0]]) if len(failed) else None,
            max_accepted_residual=float(np.max(res[ok], initial=0)),
            original_samples=int(coarse.sum()),
            peak_abs_moment_Nm=np.max(abs(local[:, :3]), axis=0).tolist(),
            peak_abs_force_N=np.max(abs(local[:, 3:]), axis=0).tolist(),
            pad_max_N=np.max(jaw[:-1], axis=0).tolist(),
            pad_min_loaded_N=jaw[active].min(axis=0).tolist(),
            pad_limit_N=cap.closing_force_per_finger,
            pad_overload_ticks=int(sum(hits)),
            pad_contact_missing_ticks=int(sum(lost)),
            max_sensor_difference_N=float(abs(raw - jaw[:-1]).max()),
            passed=bool(ok.all() and not hits.any() and not lost.any()),
        )
    if not outcomes:
        raise ValueError("No pad gripper found")
    return dict(
        plan_id=audit["plan_id"],
        execution_sha256=audit["execution_sha256"],
        control_sha256=digest(control),
        jaw_ticks=len(logs),
        sample_dt_s=dt,
        interfaces=outcomes,
        passed=all(v["passed"] for v in outcomes.values()),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write_json(args.output, evaluate(args.rollout))
