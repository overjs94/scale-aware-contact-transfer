"""Check the recorded controller decisions separately from the MuJoCo outcome."""

import json
from dataclasses import asdict

import numpy as np
from report_sequences import digest, read_json


def check_point_witness(row, key, caps, fraction):
    """Independent body balance for point tools on a single rigid body."""
    local = np.asarray(row["reactions"], dtype=float)
    expected = np.asarray(row["rhs"], dtype=float)
    active = np.asarray(row["active"], dtype=bool)
    if (
        local.shape != (len(caps), 6)
        or expected.shape != (6,)
        or active.shape != (len(caps),)
        or not np.isfinite(local).all()
        or not np.isfinite(expected).all()
    ):
        raise ValueError("Malformed point allocation")
    forces = np.einsum("ijk,ik->ij", key.rotations, local[:, 3:])
    wrench = np.r_[np.cross(key.positions, forces).sum(axis=0), forces.sum(axis=0)]
    normal = local[:, 5]
    tangent = np.linalg.norm(local[:, 3:5], axis=1)
    slacks = np.asarray([cap.mu for cap in caps]) * normal - tangent
    residual = max(
        np.max(abs(local[:, :3])),
        np.max(abs(local[~active]), initial=0.0),
        np.max(-normal),
        np.max(normal - [cap.normal_max for cap in caps]),
        np.max(tangent - fraction * np.asarray([cap.mu for cap in caps]) * normal),
        np.max(abs(wrench - expected)),
    )
    if residual >= 2.0e-5:
        raise ValueError("Invalid force allocation witness")
    return float(residual), float(np.min(slacks[active]))


def audit_decisions(folder, summary, episode):
    """Review accepted SOCP rows, fallback flags and planned support updates."""
    p = episode.problem
    policy = p.task_definition.configuration.execution
    recorded = dict(summary["policy"])
    # These options had fixed values before the tracking variant.
    recorded.setdefault("allocation_profile", "knot")
    recorded.setdefault("allocation_kernel", "sparse")
    recorded.setdefault("point_friction_fraction", 1.0)
    if recorded != json.loads(json.dumps(asdict(policy))):
        raise ValueError("Unexpected allocation settings")
    path = folder / "allocation.json"
    rows = read_json(path)
    scope = read_json(folder / "allocation-scope.json")
    inactive = [r for r in scope if r["status"] == "not_required_no_holding_interface"]
    handoff = [r for r in scope if r["status"] == "scheduled_support"]
    if (
        len(rows) != summary["total_solves"]
        or sum(r["accepted"] for r in rows) != summary["passed_solves"]
        or len(inactive) != summary["no_holding_interface_updates"]
        or len(handoff) != summary.get("scheduled_support_updates", 0)
        or len(scope) != len(inactive) + len(handoff)
        or any(r["qp_executed"] for r in scope)
    ):
        raise ValueError("Unmatched allocation counts")
    times = np.array(sorted(r["time"] for r in rows + scope))
    if (
        len(times) == 0
        or not np.isfinite(times).all()
        or abs(times[0] - episode.preparation) > 1.0e-8
        or np.any(np.diff(times) <= 0)
        or times[-1] >= episode.duration
        or np.max(np.diff(np.r_[times, episode.duration]))
        > policy.allocation_dt_s + policy.physics_dt_s + 1.0e-8
    ):
        raise ValueError("Invalid allocation clock")
    if handoff and policy.allocation_profile != "tracking":
        raise ValueError("Scheduled support is disabled")
    if policy.allocation_profile == "tracking":
        from contact_transfer.allocation_reference import scheduled_support

        groups = {spec["group_id"] for spec in p.specs}
        for row in rows + scope:
            i, k, _ = episode.phase(row["time"])
            if scheduled_support(episode.trajectories[i], k, groups) != (
                row["status"] == "scheduled_support"
            ):
                raise ValueError("Support decision differs from the planned load path")
    corrections = []
    compliant = policy.allocation_profile == "compliant"
    witnesses = []
    caps = p.hardware_capabilities
    rigid_points = p.task_definition.object.nv == 6 and all(c.kind == "P" for c in caps)
    for row in rows:
        support = None
        if compliant:
            from contact_transfer.allocation_reference import measured_support

            obj = p.task_definition.object
            env = np.asarray(row["measured_environment"], float)
            if env.shape != (obj.nv,) or not np.isfinite(env).all():
                raise ValueError("Invalid measured support")
            support = measured_support(
                obj, env, p.task_definition.configuration.target.characteristic_length_m
            )
            if (support is None) != (row["support_weights"] is None) or (
                support is not None
                and (
                    row["full_dynamics_equality_enforced"]
                    or not np.array_equal(support, row["support_weights"])
                )
            ):
                raise ValueError("Support scope mismatch")
        if not row["accepted"]:
            # A rejected optimization must have used the original command.
            if not np.array_equal(row["reactions"], episode.reactions(row["time"])):
                raise ValueError("Unexpected fallback reaction")
            continue
        if row["status"] not in ("Solved", "AlmostSolved") or not 0 <= row["residual"] < 2.0e-5:
            raise ValueError("Uncertified allocation")
        if compliant:
            actual = np.asarray(row["achieved_rhs"], float)
            requested = np.asarray(row["rhs"], float)
            if (
                actual.shape != (obj.nv,)
                or requested.shape != actual.shape
                or not np.isfinite([actual, requested]).all()
            ):
                raise ValueError("Invalid object wrench")
            mask = np.ones(obj.nv, dtype=bool) if support is None else support == 0
            delta = actual - requested
            if np.max(abs((delta + np.asarray(row["unactuated_request"]))[mask]), initial=0) >= 2.0e-5:
                raise ValueError("Unexpected balance error on a hard direction")
            if support is not None:
                corrections.append((row["time"], np.linalg.norm(np.sqrt(support) * delta)))
        if rigid_points and (row["full_dynamics_equality_enforced"] or support is not None):
            i = episode.phase(row["time"])[0]
            witnesses.append(
                check_point_witness(
                    row if support is None else dict(row, rhs=actual),
                    episode.keyframes[i],
                    caps,
                    policy.point_friction_fraction,
                )
            )
    rejected = [r["time"] for r in rows if not r["accepted"]]
    ms = np.array([r["wall_time_s"] * 1000 for r in rows])
    if not np.isfinite(ms).all() or np.any(ms < 0):
        raise ValueError("Invalid solve duration")
    return dict(
        log_sha256=digest(path),
        scope_sha256=digest(folder / "allocation-scope.json"),
        solves=len(rows),
        accepted=summary["passed_solves"],
        rejected=len(rejected),
        first_rejection_s=min(rejected, default=None),
        scheduled_support_updates=len(handoff),
        first_scheduled_support_s=min((r["time"] for r in handoff), default=None),
        no_holding_updates=len(inactive),
        full_rank_point_witnesses=len(witnesses) - (len(corrections) if rigid_points else 0),
        support_point_witnesses=len(corrections) if rigid_points else 0,
        corrected_commands=len(corrections),
        first_correction_s=min((x[0] for x in corrections), default=None),
        peak_weighted_correction_N=max((x[1] for x in corrections), default=0.0),
        max_point_residual=max((w[0] for w in witnesses), default=None),
        min_point_friction_slack_N=min((w[1] for w in witnesses), default=None),
        allocation_wall_ms_p50=float(np.median(ms)) if len(ms) else None,
        allocation_wall_ms_p95=float(np.percentile(ms, 95)) if len(ms) else None,
        allocation_calls_over_period=int(sum(ms > 1000 * policy.allocation_dt_s)),
    )
