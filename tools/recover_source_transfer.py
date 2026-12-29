"""Strict independent retries of failed source-transfer transitions."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from benchmark_sequence import parse_args, solve_intervals
from benchmark_source_transfer import prepare, recorded, reference_seeds, rollout
from benchmark_strict_pmi import PROTOCOL, sequence_args
from collect_pmi_sequence import assemble
from report_sequences import CASES, read_json

from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_validation import validate_interval
from contact_transfer.trajectory import contact_coordinate_charts


def trial_args(task, backend, out, k, cap):
    """Only the initialization and barrier settings change, on the same NLP."""
    batches = read_json(PROTOCOL)[task]["batches"]
    (batch,) = [b for b in batches if k in b["indices"]]
    options = {
        name: value
        for name, value in batch.items()
        if name not in ("indices", "predictor", "predictor_iterations")
    }
    if cap:
        # The staged solve has its own interior push and barrier schedule.
        options.pop("small_barrier", None)
    cmd = sequence_args(task, backend, out, indices=[k], **options)
    if cap:
        cmd.extend(["--ipopt-predictor-iterations", str(cap)])
    return parse_args(cmd)


def diagnose(root, task, mode, out, k, cap):
    """Paired endpoint control. Reference solutions can never enter the new plan."""
    with TemporaryDirectory() as tmp:
        p, original, *_ = prepare(root, task, mode, Path(tmp) / "ref")
        base = reference_seeds(p, task, original, original)
        fresh = recorded(root, task, mode, Path(tmp) / "current")
        report = {}
        for name, (p, keys, seeds, contacts, _) in [("reference", base), ("current", fresh)]:
            seed = seeds[k]
            seed.contact_coordinate_charts = contact_coordinate_charts(p.system, contacts[k], seed.q)
            seed.continuation["fixed_sites"] = True
            delta = np.stack([keys[j].q - original[j].q for j in (k, k + 1)])
            check = validate_interval(p, seed, contacts[k], audit_work=True)
            report[name] = dict(
                max_arm_q_change_rad=float(abs(delta[:, : p.system.object_q.start]).max()),
                max_object_q_change=float(abs(delta[:, p.system.object_q]).max()),
                independent=check,
            )
        out.mkdir(parents=True, exist_ok=False)
        write_json(out / "initial.json", report)
        for limit in [0, cap]:
            args = trial_args(task, "ipopt", out / str(limit), k, limit)
            list(solve_intervals(args, recorded=base))


def reference_motion(task, k):
    folder = PROTOCOL.parent / "data" / task / "after/ci-ddp-merit"
    row = read_json(folder / "planning.json")["intervals"][k]
    return load_interval(folder / f"interval{k}.npz", row["endpoints_sha256"])


def recover(root, task, mode, backend, caps, *, restore=(), overrides=(), barrier="default"):
    """Retry only rejected motion solves from the common external seed."""
    folder = root / task / mode / backend
    parts = sorted(folder.glob("batch*"))
    if not parts or (folder / "final").exists():
        raise ValueError("Require initial batches and no existing final plan")
    batches = [read_json(part / "planning.json") for part in parts]
    if any(
        b["backend"] != backend
        or b["task"] != task
        or not b.get("strict")
        or b["tolerance"] != 1e-6
        or b["max_motion_iterations"] != 240
        for b in batches
    ):
        raise ValueError("Require matching strict PMI input batches")
    rows = sorted(
        (r for batch in batches for r in batch["intervals"]),
        key=lambda r: r["index"],
    )
    if [r["index"] for r in rows] != list(range(CASES[task])):
        raise ValueError("Incomplete initial solve")
    failed = {r["index"] for r in rows if not r["passed"]}
    budgets = dict(overrides)
    if (
        not (set(restore) | set(budgets)) <= failed
        or set(restore) & set(budgets)
        or len(budgets) != len(overrides)
        or any(not 0 < n < 240 for n in budgets.values())
    ):
        raise ValueError("Select one recovery profile per failed motion")
    retries = []
    with TemporaryDirectory() as tmp:
        data = recorded(root, task, mode, Path(tmp))
        for row in rows:
            if row["passed"]:
                continue
            k = row["index"]
            if row["seed"] != "explicit":
                raise ValueError("Predictors require a motion interval")
            reference = reference_motion(task, k) if k in restore else None
            limits = [budgets[k]] if k in budgets else caps
            for cap in [0] if reference is not None else limits:
                path = folder / "retries" / str(k) / (str(cap) if cap else "restore")
                args = trial_args(task, backend, path, k, cap)
                args.restoration_profile = barrier
                retry, _ = solve_intervals(args, recorded=data, restoration_reference=reference)
                retries.append(path)
                if retry["passed"]:
                    break
    return assemble(parts, folder / "final", retries=retries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("task", choices=("panel", "box", "assembly"))
    parser.add_argument("mode", choices=("on", "off"))
    parser.add_argument("backend", choices=("ipopt", "ci-ddp-merit"))
    parser.add_argument("--caps", type=int, nargs="+", default=[30])
    parser.add_argument("--endpoint-control", type=int, metavar="INDEX")
    parser.add_argument(
        "--restore",
        type=int,
        nargs="+",
        default=[],
        metavar="INDEX",
        help="Restore these failed bounded-work motions instead of staging IPOPT",
    )
    parser.add_argument(
        "--predictor",
        type=int,
        nargs=2,
        metavar=("INDEX", "CAP"),
        action="append",
        default=[],
        help="Reproduce a recorded predictor budget for one failed interval",
    )
    parser.add_argument(
        "--barrier",
        choices=("default", "low", "mu-based", "regularized"),
        default="default",
        help="Profile for --restore. mu-based and regularized require IPOPT",
    )
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--dwell-direction",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="Initial keyframe pulse in task coordinates. Default is 1 -2 1",
    )
    parser.add_argument(
        "--point-control",
        nargs=2,
        type=float,
        metavar=("FILTER_SECONDS", "FORCE_K"),
        help="Set the point reaction filter time and proportional gain for a physical replay",
    )
    parser.add_argument(
        "--replay-only", action="store_true", help="Audit a fresh rollout from an existing complete plan"
    )
    parser.add_argument(
        "--allocation",
        nargs=2,
        type=float,
        metavar=("PERIOD_S", "FILTER_S"),
        help="Enable measured-state conic force redistribution for the replay",
    )
    parser.add_argument(
        "--tracking-allocation",
        type=float,
        metavar="FRICTION_FRACTION",
        help="Use the pose spline derivatives and retain the planned handoff with --allocation",
    )
    parser.add_argument(
        "--compliant-allocation",
        choices=("numpy", "eigen"),
        help="Allow measured support to adjust acceleration targets while maintaining force and effort constraints",
    )
    args = parser.parse_args()
    if args.tracking_allocation is not None:
        if args.allocation is None or not 0 < args.tracking_allocation <= 1:
            parser.error("Tracking needs --allocation and a friction fraction in (0,1]")
        args.allocation.append(args.tracking_allocation)
    if args.allocation is not None and (
        not (args.replay_only or args.execute)
        or not np.isfinite(args.allocation).all()
        or min(args.allocation) <= 0
    ):
        parser.error("Allocation requires execution and two positive finite times")
    if args.compliant_allocation:
        if args.allocation is None or args.tracking_allocation is not None:
            parser.error("Compliant control needs --allocation without --tracking-allocation")
        args.allocation.append(args.compliant_allocation)
    if any(not 0 < n < 240 for n in args.caps) or len(set(args.caps)) != len(args.caps):
        parser.error("Distinct predictor budgets within the total iteration limit required")
    if (args.barrier != "default" and not args.restore) or (
        args.barrier in ("mu-based", "regularized") and args.backend != "ipopt"
    ):
        parser.error("Select a supported barrier for arm restoration")
    if args.point_control is not None:
        if not (args.execute or args.replay_only):
            parser.error("Point feedback settings require execution")
        if not np.isfinite(args.point_control).all() or min(args.point_control) < 0:
            parser.error("Point feedback settings must be finite and nonnegative")
    if args.dwell_direction is not None and (
        not (args.execute or args.replay_only)
        or not np.isfinite(np.linalg.norm(args.dwell_direction))
        or not np.linalg.norm(args.dwell_direction)
    ):
        parser.error("A finite nonzero pulse direction requires execution")
    case = (args.root, args.task, args.mode)
    if args.endpoint_control is not None:
        if (
            args.backend != "ipopt"
            or len(args.caps) != 1
            or args.execute
            or args.restore
            or args.predictor
            or args.replay_only
        ):
            parser.error("Endpoint control uses IPOPT and one cap without execution")
        out = args.root / args.task / args.mode / "control" / str(args.endpoint_control)
        diagnose(*case, out, args.endpoint_control, args.caps[0])
        return
    if args.replay_only:
        if args.restore or args.predictor or args.execute:
            parser.error("Replay takes an existing complete plan without solver overrides")
    else:
        recover(
            *case,
            args.backend,
            args.caps,
            restore=args.restore,
            overrides=args.predictor,
            barrier=args.barrier,
        )
    if args.execute or args.replay_only:
        from audit_source_transfer import audit

        execution = dict(
            point_control=args.point_control, dwell_direction=args.dwell_direction or (1.0, -2.0, 1.0)
        )
        if args.allocation is not None:
            execution["allocation"] = args.allocation
        rollout(*case, args.backend, **execution)
        if not audit(*case, args.backend, **execution)["execution_passed"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
