"""Replay the discrete optimizers using identical continuous stage records.

Solve missing subproblems, revalidate cache hits, and compare requested interval
counts. Never mix a cold solver timing with a cache replay timing.
"""

import argparse
from dataclasses import replace
from pathlib import Path
import math

from contact_transfer.full_pipeline import FullPlanner, scenario_solver_settings
from contact_transfer.full_recording import write_json
from contact_transfer.full_scenario import FullTask
from contact_transfer.optimization import TIMING_SEEDS
from contact_transfer.sequence import SEARCH_METHODS


def compare(task, root, settings, steps, max_steps):
    rows = {}
    for search in SEARCH_METHODS:
        planner = FullPlanner(
            task, root / "planning", settings=settings, steps=steps, max_steps=max_steps
        )
        _, report = planner.search(search=search)
        write_json(root / (search + ".json"), report)
        calls = [t for t in planner.timings if t["stage"] != "keyframe"]
        failures = [r for r in report["rejections"] if "interval" in r]
        rows[search] = {
            k: report[k]
            for k in [
                "selected_types",
                "selected_assignment",
                "candidate_count",
                "accepted_candidates",
                "pruned_candidates",
                "objective",
                "screening",
            ]
        }
        rows[search].update(
            keyframe_failures=len(report["rejections"]) - len(failures),
            interval_failures=len(failures),
            accepted_interval_requests=len(calls),
            accepted_interval_cache_hits=sum(bool(t["cache_hit"]) for t in calls),
        )
    reference = rows["exhaustive"]
    matched = all(
        r["selected_types"] == reference["selected_types"]
        and r["selected_assignment"] == reference["selected_assignment"]
        and math.isclose(r["objective"], reference["objective"], rel_tol=1e-9, abs_tol=1e-8)
        for r in rows.values()
    )
    result = dict(
        task=task.id,
        interval_seed=settings.interval_seed,
        steps=steps,
        max_steps=max_steps,
        shared_stage_cache=True,
        timing_comparison_valid=False,
        matched=matched,
        searches=rows,
    )
    write_json(root / "comparison.json", result)
    if not matched:
        raise RuntimeError("Search rules disagreed on the selected sequence")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--configuration", type=Path)
    p.add_argument("--task", choices=("panel", "box", "assembly"), default="panel")
    p.add_argument("--interval-seed", choices=TIMING_SEEDS, default="smooth")
    p.add_argument("--steps", type=int, default=16)
    p.add_argument("--max-steps", type=int, default=16)
    p.add_argument("--cpu", type=float, default=240.0)
    args = p.parse_args()
    settings = replace(
        scenario_solver_settings(solver_cpu_seconds=args.cpu), interval_seed=args.interval_seed
    )
    task = FullTask.load(args.task, args.output / "task", configuration=args.configuration)
    compare(task, args.output, settings, args.steps, args.max_steps)
