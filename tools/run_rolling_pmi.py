"""Rebuild a certified straight carry, reallocate midpoint loads, replay in MuJoCo."""

import argparse
from pathlib import Path

import numpy as np
from report_sequences import read_json, same

from contact_transfer.full_recording import write_json
from contact_transfer.mobile_carry import Drive, validate_drive
from contact_transfer.mobile_panel import MobileCase, MobilePlan, run_mobile
from contact_transfer.rolling_pmi import with_rolling_pmi

ROOT = Path("docs/validation/pmi-heldout")


def seed(folder, work):
    settings = read_json(folder / "planning.json")
    model = MobileCase.load(shared_tool_directory=work)
    model.data["native_point_mu"] = model.data["optimization"]["point_mu"]
    if model.data != read_json(folder / "case.json"):
        raise ValueError("Different mobile task")
    with np.load(folder / "drive.npz") as d:
        drive = Drive(
            *(d[k] for k in ("time", "x", "speed", "acceleration", "ground")), settings["whole_body"]
        )
    with np.load(folder / "plan.npz") as p:
        plan = MobilePlan(
            model,
            *(p[k] for k in ("time", "q", "v", "a", "reactions", "torque")),
            settings["residual"],
            settings["source"],
            settings["workspace"],
            drive,
        )
    validate_drive(plan)
    if (
        plan.plan_id() != settings["plan_id"]
        or plan.plan_id() != read_json(folder / "report.json")["plan_id"]
    ):
        raise ValueError("Drive command changed")
    return plan


def verify(out):
    from audit_mobile_carry import audit

    reference = read_json(ROOT / "mobile/audit.json")
    row = audit(
        out,
        coupled=True,
        feedback=True,
        control=reference["control"],
        reserve=reference["tracking_reserve"],
    )
    same(
        reference,
        row,
        (
            "case_id",
            "compiled_model_sha256",
            "scene_sha256",
            "actuator_modes",
            "timestep",
            "engine_version",
            "initial_state_sha256",
            "control",
            "tracking_reserve",
        ),
    )
    settings = read_json(out / "planning.json")
    if reference["plan_id"] != settings["rolling_pmi"]["seed_id"] or reference["plan_id"] == row["plan_id"]:
        raise ValueError("Unmatched rolling PMI baseline")
    write_json(out / "audit.json", row)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    plan = with_rolling_pmi(seed(ROOT / "mobile", args.output))
    print(plan.rolling.checks, flush=True)
    if not args.check_only:
        _, _, report, _ = run_mobile(
            args.output,
            plan=plan,
            shared_tool=True,
            point_admittance=True,
            progress=lambda *a, **kw: print(a, kw),
            **read_json(ROOT / "protocol.json")["control"],
        )
        verify(args.output)
        print(report["execution_passed"])


if __name__ == "__main__":
    main()
