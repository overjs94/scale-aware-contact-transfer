"""Reproduce exploratory gain checks outside the paired controller table."""

from argparse import ArgumentParser
from pathlib import Path

from benchmark_joint_lift import audit_run, execute, jobs, protocol

from contact_transfer.full_recording import write_json


def cases(root):
    for name, a, t, n in (
        ("fast", 0.003, 0.2, 6.0),
        ("damped", 0.0004, 0.4, 10.0),
        ("balanced", 0.0006, 0.26666666666666666, 12.0),
        ("normal", 0.0008, 0.2, 10.0),
        ("low", 0.0002, 0.2, 10.0),
    ):
        spec = protocol("nominal")
        ctrl = spec["control"]
        ctrl["admittance_time_constant_s"] = t
        ctrl["guard"]["normal_reference_min_N"] = n
        ctrl["guard"]["force_mobility_m_per_Ns"] = a
        if name == "normal":
            ctrl["guard"]["normal_only"] = True
        for job in jobs(root / name, spec, root / "plans"):
            mode, solver, label = job[1].parts[-3:]
            if name == "fast":
                if (mode, solver, label) != ("on", "ipopt", "baseline"):
                    continue
            elif solver != "ci-ddp-merit" or label != "late":
                continue
            yield name, job, spec


def pilots(root, path, *, rescore_only=False):
    rows = []
    cache = {}
    for name, job, spec in cases(root):
        folder, out, opts, ctrl = job
        if not rescore_only:
            execute(job)
        score = audit_run(folder, out, opts, ctrl, cache, spec)
        mode, solver, label = out.parts[-3:]
        rows.append(dict(stage=name, mode=mode, solver=solver, label=label, control=ctrl, **score))
    write_json(path, rows)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("path", type=Path)
    parser.add_argument("--rescore-only", action="store_true")
    args = parser.parse_args()
    pilots(args.root, args.path, rescore_only=args.rescore_only)
