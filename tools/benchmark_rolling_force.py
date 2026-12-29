"""Fixed rolling PMI commands under signed lateral disturbances during straight carry."""

import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np
from audit_mobile_carry import audit
from report_sequences import digest, read_json, same
from run_rolling_pmi import ROOT, seed

from contact_transfer.full_recording import write_json
from contact_transfer.mobile_panel import run_mobile
from contact_transfer.perturbations import WrenchPulse
from contact_transfer.rolling_pmi import rolling_loads

BASE = Path("docs/validation/pmi-target/mobile")


def pulse_for(plan, sign):
    start, end = plan.drive.times[[0, -1]]
    if sign not in (-1, 1) or end - start < 0.5:
        raise ValueError("Expected a signed lateral pulse in a moving segment")
    return WrenchPulse("panel", float((start + end) / 2 - 0.25), 0.5, (0.0, float(sign), 0.0))


def run(out, baseline, sign):
    reference = read_json(BASE / "audit.json")
    if digest(baseline / "execution.npz") != reference["execution_sha256"]:
        raise ValueError("Unmatched original carry")
    plan = seed(ROOT / "mobile", out)
    pulse = pulse_for(plan, sign)
    vertices = np.zeros((2, 6))
    vertices[:, 4] = [1.0, -1.0]
    plan = replace(plan, rolling=rolling_loads(plan, verify_vertices=vertices))
    if plan.plan_id() != reference["plan_id"]:
        raise ValueError("Rolling allocation changed")

    def progress(stage, **kw):
        if kw.get("time_s", 0) % 5 == 0:
            print(stage, kw, flush=True)

    _, trace, report, flags = run_mobile(
        out,
        plan=plan,
        shared_tool=True,
        point_admittance=True,
        disturbances=[pulse],
        progress=progress,
        **reference["control"],
    )
    row = audit(
        out,
        coupled=True,
        feedback=True,
        control=reference["control"],
        reserve=reference["tracking_reserve"],
        expected_pulses=[pulse],
    )
    same(
        row,
        reference,
        (
            "case_id",
            "plan_id",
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
    start = round(pulse.start / row["timestep"])
    end = round((pulse.start + pulse.duration) / row["timestep"])
    with np.load(baseline / "execution.npz") as prior:
        for name in ("q", "torque", "object_pose"):
            if not np.array_equal(getattr(trace, name)[:start], prior[name][:start]):
                raise ValueError("Diverged before the pulse in " + name)
        motion = trace.object_pose[:, 0, :3] - prior["object_pose"][:, 0, :3]
        delta = np.linalg.norm(motion, axis=1)
    displacement = trace.object_pose[end, 1, 0] - trace.object_pose[start, 1, 0]
    if not displacement > 0 or not np.max(delta[start:end]) > 0:
        raise ValueError("No drive or no panel response during pulse")
    row.update(
        verification=plan.rolling.checks,
        pulse=pulse.to_dict(),
        reference_sha256=reference["execution_sha256"],
        prefix_ticks=start,
        travel_during_pulse_m=displacement,
        peak_panel_difference_m=np.max(delta),
        end_panel_difference_m=delta[-1],
        pulse_contacts_missing=np.sum(~flags[start:end, :2].astype(bool), axis=0).tolist(),
        released=report["all_tools_released"],
        carrying_contact_fraction=report["carrying_contact_fraction"],
    )
    write_json(out / "audit.json", row)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("baseline", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("sign", type=int, choices=(-1, 1))
    a = cli.parse_args()
    run(a.output, a.baseline, a.sign)
