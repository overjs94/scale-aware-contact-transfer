"""Compare fixed-posture optimizations on an identical time grid and replay the hybrid sequence."""
import argparse
from dataclasses import replace
from pathlib import Path
from time import process_time, perf_counter

import numpy as np

from contact_transfer.equation_contract import audit_episode
from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import FullEpisode, run_full_episode
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_recording import write_json
from contact_transfer.full_trajectory import solve_interval
from export_full_recording import load_recorded_plan


def compare(root, task, out, backend, rounds, execute):
    out.mkdir(parents=True, exist_ok=False)
    problem, keys, original, contacts, report = load_recorded_plan(root, task, model_directory=out/'models')
    intervals = list(original)
    rows = []
    summary = dict(task=task, backend=backend, baseline_passed=report['execution_passed'],
                   rounds=rounds, trials=rows, reused_indices=[], all_dwells_reoptimized=False)
    for k, previous in enumerate(original):
        if previous.objective_mode != 'fixed_mode_dwell':
            summary['reused_indices'].append(k)
            continue
        left, right = keys[k:k+2]
        for i in range(rounds):
            for policy in (('auto', 'compact') if i%2 == 0 else ('compact', 'auto')):
                settings = replace(scenario_solver_settings(solver_cpu_seconds=600),
                                   interval_backend=backend, interval_policy=policy)
                row = dict(index=k, policy=policy, round=i+1, steps=len(previous.dt), passed=False)
                print(k, i+1, policy, flush=True)
                start, cpu = perf_counter(), process_time()
                try:
                    r, _, checks = solve_interval(problem, k, left, right, settings,
                                                  steps=row['steps'], timings=row)
                    if (r.objective_mode != 'fixed_mode_dwell' or not checks['passed']
                          or not np.allclose(r.q, previous.q, atol=1e-10, rtol=0)
                          or not np.allclose(r.dt, previous.dt, atol=1e-12, rtol=0)):
                        raise ValueError('Dwell mechanics or grid mismatch')
                    row.update(passed=True, objective=r.objective, residual=r.primal_residual,
                               blocks=r.continuation.get('dwell_block_sizes'), independent=checks)
                    if i == 0 and policy == 'compact':
                        intervals[k] = r
                except (RuntimeError, ValueError) as error:
                    row['error'] = str(error)[:300]
                row.update(cpu_s=process_time()-cpu, wall_s=perf_counter()-start)
                rows.append(row)
                write_json(out/'comparison.json', summary)
                print(row['passed'], row.get('objective'), row['cpu_s'], row.get('error', ''), flush=True)
    summary['all_dwells_reoptimized'] = bool(rows) and all(row['passed'] for row in rows)
    if summary['all_dwells_reoptimized']:
        summary['total_cpu_s'] = {policy:sum(row['cpu_s'] for row in rows if row['policy']==policy)
                                  for policy in ('auto', 'compact')}
        summary['max_paired_objective_delta'] = max(abs(a['objective']-b['objective'])
                                                    for a,b in zip(rows[::2], rows[1::2]))
    write_json(out/'comparison.json', summary)
    if not summary['all_dwells_reoptimized']:
        raise RuntimeError("Incomplete dwell comparison")
    if execute:
        episode = FullEpisode(problem, keys, intervals, contacts)
        trace, controller, scene, geometry = run_full_episode(episode, out/'native',
            progress=lambda t, d: print(f'{t:.1f}/{d:.1f}', flush=True))
        result = assess(episode, trace, controller, scene, geometry=geometry)
        result.update(contract=audit_episode(episode), case_id=trace.metadata['case_id'],
                      plan_id=trace.metadata['plan_id'], scene_sha256=trace.metadata['scene_sha256'])
        write_json(out/'result.json', result)
        print('execution', result['execution_passed'], result['task_metrics'])
        if not result['execution_passed']:
            raise RuntimeError("Physical replay failed")


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--task', choices=['panel','box','assembly'], required=True)
    cli.add_argument('--root', type=Path, default=Path('docs/validation/short-tip/plans'))
    cli.add_argument('--output', type=Path, required=True)
    cli.add_argument('--rounds', type=int, default=2)
    cli.add_argument('--backend', choices=['ci-ddp','ipopt'], default='ci-ddp')
    cli.add_argument('--execute', action='store_true')
    args = cli.parse_args()
    if args.rounds < 1:
        cli.error('At least one repetition is required')
    compare(args.root, args.task, args.output, args.backend, args.rounds, args.execute)
