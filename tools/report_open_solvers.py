"""Validate the material-matched mixed-arm CSE experiment against its raw traces."""
from pathlib import Path
import argparse
import shutil
import numpy as np
from report_sequences import validate_trial, native, same, check_pair, write_json


def audit(root, out):
    rows, trials, traces, initial = [], [], [], []
    for backend in ("ci-ddp", "ci-ddp-cse"):
        folder = root / backend
        plan = validate_trial(folder, "mix", backend)
        result, x0 = native(folder, "mix", backend, plan, "admittance",
                            material=True, run_folder=folder / "replay")
        trials.append(plan)
        traces.append(result)
        initial.append(x0)
        rows.append(dict(backend=backend, passed=result["execution_passed"],
                         objective=plan["objective"], cpu_s=plan["total_cpu_s"],
                         wall_s=plan["total_wall_s"], solver_cpu_s=plan["solver_cpu_s"],
                         intervals=[dict(formulation=r["structure"]["formulation"],
                                         **{k:r[k] for k in ("method","index","total_cpu_s","objective")})
                                    for r in plan["intervals"]]))
    check_pair(*trials)
    same(*traces, ("case_id","scene_sha256","compiled_model_sha256",
                   "engine_version","timestep","control","actuator_modes","native_point_mu"))
    start_error = float(np.max(abs(initial[0]-initial[1])))
    if not np.isfinite(start_error) or start_error > 2e-5:  # same gate as report_sequences.audit
        raise ValueError("Initial states differ")
    for plan, result in zip(trials, traces):
        dst = out / plan["backend"]
        dst.mkdir(exist_ok=True, parents=True)
        write_json(dst / "planning.json", plan)
        write_json(dst / "material.json", result)
        for row in plan["intervals"]:
            name = f"interval{row['index']}.npz"
            shutil.copyfile(root / plan["backend"] / name, dst / name)
    write_json(out / "comparison.json", dict(max_initial_pose_difference=start_error, trials=rows))
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    print(audit(args.root, args.output))
