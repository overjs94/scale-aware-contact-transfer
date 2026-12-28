"""Find directly checkable separation witnesses for rejected rigid point-force requests."""

import argparse
from pathlib import Path

import numpy as np
from measure_pmi_pulse import reconstruct
from report_sequences import digest, read_json
from scipy.optimize import linprog

from contact_transfer.full_recording import atomic_npz


def cone_separation(positions, rotations, mu, active, rhs):
    """A separation certificate for infeasible rigid point-force requests, ignoring all upper limits."""
    cross = np.cross(positions[:, None, :], rotations.swapaxes(1, 2))
    G = np.concatenate([cross, rotations.swapaxes(1, 2)], axis=2)[active]
    friction = np.asarray(mu)[active]
    # Inscribed polygon only generates a candidate. Certify against the circular cones below.
    vertices = 16
    theta = np.arange(vertices) * (2 * np.pi / vertices)
    tangent = np.stack([np.cos(theta), np.sin(theta)], axis=1) @ G[:, :2]
    inequalities = G[:, None, 2] - friction[:, None, None] * tangent / np.cos(np.pi / vertices)
    A = inequalities.reshape(-1, 6)
    result = linprog(rhs, A_ub=-A, b_ub=np.full(len(A), -1.0e-6), bounds=(-1, 1), method="highs")
    if not result.success:
        return None
    y = result.x
    rates = G @ y
    if np.min(
        rates[:, 2] - friction * np.linalg.norm(rates[:, :2], axis=1)
    ) <= 1.0e-9 or y @ rhs >= -2.0e-5 * np.linalg.norm(y, 1):
        return None
    return y


def certify(rollout, output):
    episode, _, _, _ = reconstruct(rollout)
    p = episode.problem
    caps = p.hardware_capabilities
    if p.task_definition.object.nv != 6 or any(c.kind != "P" for c in caps):
        raise ValueError("Requires a single rigid body with point contacts")
    audit = read_json(rollout / "audit.json")
    log = rollout / "native/allocation.json"
    if digest(log) != audit["allocation"]["log_sha256"]:
        raise ValueError("Unmatched allocation decisions")
    rows = [r for r in read_json(log) if not r["accepted"]]
    if not rows or len(rows) != audit["allocation"]["rejected"]:
        raise ValueError("Expected a nonempty list of audited rejections")
    mu = [c.mu for c in caps]
    phases = []
    witnesses = []
    for row in rows:
        if not row["full_dynamics_equality_enforced"]:
            raise ValueError("Projected balance is outside the certificate scope")
        i = episode.phase(row["time"])[0]
        phases.append(i)
        key = episode.keyframes[i]
        y = cone_separation(
            np.asarray(key.positions),
            np.asarray(key.rotations),
            mu,
            np.asarray(row["active"], bool),
            row["rhs"],
        )
        # A zero row explicitly marks a request without a certificate.
        witnesses.append(np.zeros(6) if y is None else y)
    arrays = {k: np.asarray([r[k] for r in rows]) for k in ("time", "rhs", "status", "active")}
    atomic_npz(
        output,
        **arrays,
        mu=mu,
        phase=phases,
        witness=witnesses,
        log_sha256=digest(log),
        plan_id=audit["plan_id"],
    )
    print("Certified", np.count_nonzero(np.linalg.norm(witnesses, axis=1)), "of", len(rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    certify(args.rollout, args.output)
