"""Counterbalance numerical profiles on identical, independently checked inputs.

One process, alternating order, with wall/process times. Use qualify_solver.py
in an isolated child first when probing a new native library.
"""

import argparse
from importlib.metadata import version
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter, process_time

import numpy as np

from qualify_solver import prepare
from evaluation_summary import summarize
from contact_transfer.optimization import TIMING_SEEDS


def compare(args):
    profiles = args.profiles
    rows = []
    stages = []
    configs = []
    with TemporaryDirectory() as tmp:
        for profile in profiles:
            expand = profile in ("expand", "expand-spral", "expand-bounds")
            bounds = profile in ("bounds", "expand-bounds")
            spral = profile in ("spral", "expand-spral")
            seed = profile if profile in TIMING_SEEDS else "smooth"
            if args.stage != "cito" and seed != "smooth":
                raise ValueError("Shooting seeds apply to CITO only")
            options = argparse.Namespace(
                **vars(args), backend="ipopt", expand=expand, spral=spral, bounds=bounds, seed=seed
            )
            configs.append(options)
            stages.append(prepare(options, Path(tmp) / profile))
        versions = {p: version(p) for p in ["numpy", "scipy", "casadi", "mujoco", "pin"]}
        if any(m in profiles for m in ("ddp", "fddp", "csqp")):
            versions["crocoddyl"] = version("crocoddyl")
        if "csqp" in profiles:
            versions["mim-solvers"] = version("mim-solvers")
        data = dict(
            versions=versions,
            task=args.task,
            stage=args.stage,
            index=args.index,
            profiles=profiles,
            rounds=args.rounds,
            ipopt_cpu_limit_s=args.cpu,
            threads={
                k: os.environ.get(k)
                for k in ["OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"]
            },
            trials=rows,
        )
        args.output.parent.mkdir(parents=True, exist_ok=True)
        for r in range(args.rounds):
            order = np.roll(np.arange(len(profiles)), -r)
            for j in order:
                if stages[j] is None:
                    # A rejected solve may have left a seed or cached iterate.
                    # Rebuild outside the timed region in a fresh directory.
                    stages[j] = prepare(configs[j], Path(tmp) / f"{profiles[j]}-{r}")
                start, cpu = perf_counter(), process_time()
                try:
                    result = dict(passed=True, **stages[j]())
                except (RuntimeError, ValueError) as exc:
                    result = dict(passed=False, error=str(exc)[:450])
                result.update(
                    seconds=perf_counter() - start,
                    process_seconds=process_time() - cpu,
                    profile=profiles[j],
                    round=r + 1,
                )
                rows.append(result)
                data["summary"] = summarize(data)
                args.output.write_text(
                    json.dumps(data, indent=2, allow_nan=False, default=lambda x: x.item()) + "\n"
                )
                if not result["passed"]:
                    stages[j] = None
    print(json.dumps(data["summary"], indent=2))
    if not all(t["passed"] for t in rows):
        raise RuntimeError("Rejected trials retained in the report")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("panel", "box", "assembly"), default="panel")
    parser.add_argument("--stage", choices=("source", "target", "cito"), required=True)
    parser.add_argument("--root", type=Path, default=Path("docs/validation/research_2026-11-24/plans"))
    parser.add_argument("--index", type=int)
    parser.add_argument("--cpu", type=float)
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument(
        "--profiles",
        nargs="+",
        required=True,
        choices=("base", "expand", "spral", "expand-spral", "bounds", "expand-bounds",
                 *TIMING_SEEDS[1:]),
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.cpu is None:
        args.cpu = 180.0 if args.stage == "source" else 150.0
    if not np.isfinite(args.cpu) or args.cpu <= 0:
        parser.error("CPU budget must be positive")
    if args.index is None:
        args.index = 1 if args.stage == "cito" else 0
    if args.index < 0 or args.rounds < 1 or len(set(args.profiles)) != len(args.profiles):
        parser.error("Select distinct profiles, positive rounds and a valid index")
    compare(args)
