"""Check and combine fresh PMI interval solves, retaining the cost of failed trials."""
import argparse
from pathlib import Path
import shutil

import numpy as np

from contact_transfer.full_recording import load_interval, write_json
from report_sequences import digest, read_json, same
from replay_sequence import check_update


FIELDS = ('task', 'backend', 'input_report_sha256', 'keyframes', 'policy', 'derivatives',
          'seed', 'budget', 'configuration_update', 'fixed_sites', 'max_num_dir',
          'tolerance', 'acceptance')
COMPARABLE = ('index', 'steps', 'start', 'end', 'endpoints_sha256', 'seed',
              'nx', 'ng', 'initial_sha256')
TIMERS = ('solver_cpu_s', 'solver_wall_s', 'total_cpu_s', 'total_wall_s')


def collect(first, retries, out):
    """A retry may lift one scalar per arm/cell. Check the new seed across solvers."""
    plan = read_json(first/'planning.json')
    rows = plan['intervals']
    if (plan['seed'] != 'archived_motion' or
            [r['index'] for r in rows] != list(range(plan['keyframes'] - 1))):
        raise ValueError('Expected one initial attempt for every PMI interval')
    sources = [first] * len(rows)
    return _retry(plan, sources, retries, out)


def _retry(plan, sources, retries, out):
    rows = plan['intervals']
    attempts = [[] for _ in rows]
    for folder in retries:
        batch = read_json(folder/'planning.json')
        same(plan, batch, FIELDS)
        if plan.get('strict'):
            same(plan, batch, ('strict', 'max_motion_iterations', 'independent_tolerance'))
        for row in batch['intervals']:
            k = row['index']
            if k < 0 or k >= len(rows) or rows[k]['passed']:
                raise ValueError('Only failures can be retried')
            if plan.get('strict'):
                same(rows[k], row, ('max_iterations',))
                for key, default in [('tight_work', False), ('analytic_work', False), ('integration_scale', 1.)]:
                    if rows[k].get(key, default) != row.get(key, default):
                        raise ValueError(f'Unmatched {key}')
            form = row.get('work_form', 'direct')
            if form != rows[k].get('work_form', 'direct'):
                same(rows[k], row, COMPARABLE[:6])
                if form not in ('bounded', 'bounded-projection') or row['seed'] != 'explicit':
                    raise ValueError('Invalid work reformulation')
                # Each lifted coefficient adds one scalar, one equality and one box.
                base = (attempts[k] or [rows[k]])[0]
                extra = row['nx'] - base['nx']
                if extra <= 0 or extra % row['steps'] or row['ng'] < base['ng'] + 2*extra:
                    raise ValueError('Unexpected work lift dimensions')
            else:
                same(rows[k], row, COMPARABLE)
            attempts[k].append(rows[k])
            rows[k], sources[k] = row, folder
    return _write(plan, sources, attempts, out)


def assemble(parts, out, *, dwell=None, retries=()):
    """Combine disjoint strict batches. A dwell ablation shares all moving intervals."""
    if not parts:
        raise ValueError('Expected strict PMI batches')
    plan = read_json(parts[0]/'planning.json')
    if not plan.get('strict') or plan['seed'] != 'archived_motion':
        raise ValueError('Strict matched PMI batches required')
    pairs = []
    for part in parts:
        batch = read_json(part/'planning.json')
        same(plan, batch, (*FIELDS, 'strict', 'max_motion_iterations', 'independent_tolerance'))
        pairs.extend((r, part) for r in batch['intervals'])
    pairs.sort(key=lambda pair:pair[0]['index'])
    rows = [r for r, _ in pairs]
    sources = [src for _, src in pairs]
    if [r['index'] for r in rows] != list(range(plan['keyframes'] - 1)):
        raise ValueError('Missing or overlapping PMI batches')
    plan['intervals'] = rows
    if dwell is not None:
        baseline = read_json(dwell/'planning.json')
        same(plan, baseline, [f for f in (*FIELDS, 'strict', 'independent_tolerance') if f != 'policy'])
        stationary = [r['index'] for r in rows if r.get('method') == 'fixed_mode_dwell']
        if (plan['policy'] != 'compact' or baseline['policy'] != 'auto' or not stationary
                or [r['index'] for r in baseline['intervals']] != stationary):
            raise ValueError('Expected exactly the uncompressed dwell intervals')
        for row in baseline['intervals']:
            k = row['index']
            same(row, rows[k], (*COMPARABLE[:6], 'method', 'candidates', 'duration_s'))
            rows[k], sources[k] = row, dwell
        plan.update(policy='auto', shared_non_dwell=True)
    return _retry(plan, sources, retries, out)


def _write(plan, sources, attempts, out):
    rows = plan['intervals']
    if not all(r['passed'] for r in rows):
        raise ValueError('Refusing to assemble a partial plan')
    for k, row in enumerate(rows):
        path = sources[k]/f'interval{k}.npz'
        result = load_interval(path, row['endpoints_sha256'])
        check_update(plan, row, result)
        if (result.objective != row['objective'] or not np.isfinite(result.objective)
                or not row['independent']['passed'] or len(result.dt) != row['steps']
                or result.continuation['motion_iterations'] != row['iterations']):
            raise ValueError(f'Invalid solution for interval {k}')
        row.update(solution_sha256=digest(path), failed_attempts=attempts[k])
    charged = rows + [item for group in attempts for item in group]
    for timer in TIMERS:
        if any(not np.isfinite(r[timer]) or r[timer] < 0. for r in charged):
            raise ValueError(f'Invalid {timer}')
    plan.pop('sequence_wall_s', None)
    plan['initial_max_motion_iterations'] = plan.pop('max_motion_iterations')
    plan.update(planned=True, objective=sum(r['objective'] for r in rows),
                accepted_times={key: sum(r[key] for r in rows) for key in TIMERS},
                **{key: sum(r[key] for r in charged) for key in TIMERS})
    out.mkdir(parents=True, exist_ok=False)
    for k, source in enumerate(sources):
        name = f'interval{k}.npz'
        shutil.copyfile(source/name, out/name)
    write_json(out/'planning.json', plan)
    return plan


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--parts', action='store_true', help='Treat arguments as disjoint strict batches')
    parser.add_argument('--dwell', type=Path, help='Paired ablation using uncompressed dwell solves')
    parser.add_argument('retries', type=Path, nargs='*')
    args = parser.parse_args()
    if args.parts:
        assemble([args.first, *args.retries], args.output, dwell=args.dwell)
    elif args.dwell is not None:
        parser.error('--dwell requires --parts')
    else:
        collect(args.first, args.retries, args.output)
