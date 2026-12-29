"""Freeze an in-margin paired experiment from the static corner capacities alone."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from benchmark_source_transfer import recorded
from report_sequences import digest

from contact_transfer.full_recording import write_json
from contact_transfer.full_validation import numeric_contact
from contact_transfer.generalized_conic import fixed_generalized_margin
from contact_transfer.trajectory import Contact


def capacities(root, mode, work):
    problem, keys, *_ = recorded(root, "panel", mode, work)
    key = keys[0]
    sys = problem.system
    load = problem.task_load(key.q[sys.object_q])
    if (
        key.environment_reactions
        or not np.array_equal(load.E, np.eye(6))
        or any(c.kind != "P" for c in problem.capabilities)
    ):
        raise ValueError("Requires an unsupported, three-point, rigid-body first key")
    maps = []
    torque = []
    for i, (f, frame, cap, p, R) in enumerate(
        zip(
            problem.task_definition.features,
            problem.frames,
            problem.capabilities,
            key.positions,
            key.rotations,
            strict=True,
        )
    ):
        contact = Contact(
            f.id, p, R[:, 2], cap, robot_index=i, frame=frame, object_frame=f.frame, rotation_object=R
        )
        _, J, *_ = numeric_contact(problem, contact, key.q)
        expanded = np.c_[np.zeros((sys.nv, 3)), J.T]
        maps.append(-expanded[sys.object_v])
        torque.append(np.asarray(sys.B).T @ expanded)
    gravity = np.concatenate(
        [r.gravity(key.q[qs]) for r, qs in zip(problem.robots, sys.q_slices, strict=True)]
        + [-load.nominal]
    )
    rows = []
    for vertex in load.vertices:
        ray = SimpleNamespace(nominal=load.nominal, E=load.E, D=load.D, vertices=vertex[None, :])
        check = fixed_generalized_margin(
            maps,
            ray,
            problem.capabilities,
            torque_gravity=np.asarray(sys.B).T @ gravity,
            torque_maps=torque,
            effort=sys.effort,
            witness_weight=0.0,
        )
        if not check["certificate"] or check["rho"] < key.rho - 2e-5:
            raise ValueError("Unverified directional capacity")
        rows.append(dict(vertex=vertex.tolist(), radius=check["rho"], residual=check["primal_residual"]))
    return dict(
        rho=key.rho,
        source_margin=mode,
        pose=key.q[sys.object_q].tolist(),
        scale=np.diag(load.D).tolist(),
        key_sha256=digest(root / "panel" / mode / "keys/key0.npz"),
        rows=rows,
    )


def design(root):
    with TemporaryDirectory() as d:
        keys = {mode: capacities(root, mode, Path(d) / mode) for mode in ("on", "off")}
    if any(keys["on"][k] != keys["off"][k] for k in ("pose", "scale")):
        raise ValueError("Not the same object or disturbance basis")
    # Ranking uses static witnesses only. Balance it with opposite directions.
    ranks = np.argsort([r["radius"] for r in keys["off"]["rows"]], kind="stable")
    corners = [int(i) for i in ranks[:4]]
    cases = []
    for i in sorted(set(corners + [63 - i for i in corners])):
        v = keys["off"]["rows"][i]["vertex"]
        cases.append(dict(name=f"corner{i}", u=v, fraction=0.95, start=2.75, duration=0.50, mass=1.0))
    for k in (3, 4, 5):
        for sign in (-1, 1):
            cases.append(
                dict(
                    name=f"axis{k}_{sign}",
                    u=(sign * np.eye(6)[k]).tolist(),
                    fraction=0.95,
                    start=2.75,
                    duration=0.50,
                    mass=1.0,
                )
            )
    for i in sorted(corners):
        v = keys["off"]["rows"][i]["vertex"]
        for label, frac, start, duration, mass in (
            ("slow", 0.95, 2.4, 1.0, 1.0),
            ("short", 0.95, 2.9, 0.2, 1.0),
            ("half", 0.50, 2.75, 0.5, 1.0),
            ("load", 0.70, 2.75, 0.5, 1.02),
            ("light", 0.70, 2.75, 0.5, 0.98),
        ):
            cases.append(
                dict(name=f"{label}{i}", u=v, fraction=frac, start=start, duration=duration, mass=mass)
            )
    return dict(
        keys=keys,
        common_radius=min(k["rho"] for k in keys.values()),
        selected=corners,
        cases=cases,
        protocol="First static dwell. Unit box, pure force axes and signed six-axis corners. Fixed world pulses about the body origin. Evaluate pose, joint effort, loaded contact and P friction for 2.1 to 3.9 s. Report all pairs.",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write_json(args.output, design(args.root))
