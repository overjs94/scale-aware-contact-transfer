"""Solve all intervals of a viewer task and assess its native MuJoCo execution."""
import argparse
import json
import math
from pathlib import Path

from benchmark_sequence import DEFAULT_ROOT, solve_sequence
from contact_transfer.transfer_lift import setup, optimize_lift
from contact_transfer.optimization import INTERVAL_FACTORIES, INTERVAL_POLICIES
from replay_sequence import replay
from replay_lift import run as replay_lift

SUPPORT = {"mix": "rb5", "rby": "panda"}


def parse_args(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--task", required=True, choices=("panel", "box", "assembly", *SUPPORT))
    cli.add_argument("--backend", required=True, choices=(*INTERVAL_FACTORIES, "ipopt"))
    cli.add_argument("--interval-policy", choices=INTERVAL_POLICIES, default="auto",
                     help="compact optimizes repeated fixed-posture force cells once")
    cli.add_argument("--mode", default="execution", choices=("execution", "admittance", "material"),
                     help="execution uses the original controller. Lift-only variants add "
                          "admittance or admittance with matched point friction (material).")
    cli.add_argument("--output", required=True, type=Path, help="New output directory")
    cli.add_argument("--strict-pmi", action="store_true",
                     help="Use strict centered PMI and compact stationary handover intervals")
    cli.add_argument("--lift-config", type=Path, help="Handover planning and control settings")
    cli.add_argument("--servo-guard", type=Path,
                     help="JSON with servo fractions and support normal preload for a lift")
    cli.add_argument("--shared-tool", action="store_true",
                     help="Use the canonical sphere on both lift supports, replacing the left hand")
    cli.add_argument("--admittance-time-constant-s", type=float,
                     help="Shared point admittance time constant for admittance or material mode")
    args = cli.parse_args(argv)
    if args.strict_pmi and (args.task not in SUPPORT or args.backend not in ('ipopt','ci-ddp-merit')):
        cli.error("--strict-pmi requires a handover task and IPOPT or CI-DDP merit")
    if args.lift_config and args.task not in SUPPORT:
        cli.error("--lift-config requires a handover task")
    if args.servo_guard and (args.task not in SUPPORT or args.mode == 'execution'):
        cli.error("--servo-guard requires lift admittance or material mode")
    tau = args.admittance_time_constant_s
    if tau is not None and (args.mode == "execution" or not math.isfinite(tau) or tau <= 0):
        cli.error("A positive finite time constant requires admittance or material mode")
    if args.shared_tool and args.task not in SUPPORT:
        cli.error("Only handovers have an optional mobile tool")
    if args.task not in SUPPORT and args.mode != "execution":
        cli.error("admittance and material apply only to the two handovers (mix, rby)")
    if args.task in SUPPORT and args.interval_policy != "auto":
        cli.error("Lift-only sequences use the auto policy")
    return args


def run(args):
    folder = args.output
    if args.task in SUPPORT:
        config = json.loads((args.lift_config or Path("configs/transfer-lift.json")).read_text())
        if args.shared_tool:
            config["shared_tool"] = True
        folder.mkdir(parents=True, exist_ok=False)
        if args.strict_pmi:
            import casadi as ca
            previous = ca.GlobalOptions.getMaxNumDir()
            try:
                ca.GlobalOptions.setMaxNumDir(16)
                problem = setup(folder, SUPPORT[args.task], config)
                plan = optimize_lift(problem, args.backend, folder, strict_pmi=True)
            finally:
                ca.GlobalOptions.setMaxNumDir(previous)
        else:
            problem = setup(folder, SUPPORT[args.task], config)
            plan = optimize_lift(problem, args.backend, folder)
        if plan["planned"]:
            override = {}
            if args.servo_guard:
                override["guard"] = json.loads(args.servo_guard.read_text())
            if args.admittance_time_constant_s is not None:
                override["admittance_time_constant_s"] = args.admittance_time_constant_s
            return replay_lift(folder, folder / "replay", config,
                               control="feedforward" if args.mode == "execution" else "admittance",
                               match_point_mu=args.mode == "material", **override)
    else:
        settings = argparse.Namespace(task=args.task, backend=args.backend, output=folder,
                                      indices=None, policy=args.interval_policy, budget=600., root=DEFAULT_ROOT)
        if solve_sequence(settings)["planned"]:
            return replay(DEFAULT_ROOT, folder, folder / "replay")
    print("Planning failed. See", folder / "planning.json")
    return False


if __name__ == "__main__":
    raise SystemExit(0 if run(parse_args()) else 1)
