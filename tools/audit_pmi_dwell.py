"""Audit paired compact and uncompressed executions of the same PMI motions."""
import argparse
from pathlib import Path

import numpy as np

from audit_pmi_tasks import compare, write_intervals
from collect_pmi_sequence import COMPARABLE, FIELDS, TIMERS
from contact_transfer.full_recording import load_interval, write_json
from replay_sequence import check_update
from report_sequences import digest, read_json, same


def check_expansion(result, counts):
    """A compact dwell must reconstruct every torque and impulse on the original grid."""
    if (result.objective_mode != 'fixed_mode_dwell' or not counts
            or any(type(n) is not int or n < 1 for n in counts)
            or sum(counts) != len(result.dt) or not np.all(result.dt == result.dt[0])
            or result.continuation.get('dwell_block_sizes') != counts
            or np.any(result.v) or not np.all(result.q == result.q[0])):
        raise ValueError('Invalid dwell expansion')
    starts = np.cumsum([0, *counts[:-1]])
    for values in [result.tau, *result.impulses.values()]:
        if not np.array_equal(values, np.repeat(values[starts], counts, axis=0)):
            raise ValueError('Dwell control or impulse changed within a block')


def paired_dwell(baseline, compact):
    a, b = [read_json(path/'planning.json') for path in (baseline, compact)]
    same(a, b, [key for key in (*FIELDS, 'strict', 'independent_tolerance') if key != 'policy'])
    if (not a['strict'] or a['policy'] != 'auto' or b['policy'] != 'compact'
            or not a['shared_non_dwell']):
        raise ValueError('Expected a strict dwell ablation')
    grids = {}
    for x, y in zip(a['intervals'], b['intervals'], strict=True):
        if x['method'] != 'fixed_mode_dwell':
            # Shared numerical outputs and time samples isolate the dwell effect.
            if x != y:
                raise ValueError('Moving interval changed')
            continue
        same(x, y, (*COMPARABLE[:6], 'candidates','method','duration_s','actual_update'))
        if 'dwell_block_sizes' in x or y['nx'] >= x['nx']:
            raise ValueError('Missing dwell reduction')
        k = x['index']
        first, second = [load_interval(d/f'interval{k}.npz', x['endpoints_sha256'])
                         for d in (baseline, compact)]
        if (not all(np.array_equal(getattr(first,key), getattr(second,key)) for key in ('q','v','dt'))
                or 'dwell_block_sizes' in first.continuation):
            raise ValueError('Dwell grid changed')
        check_expansion(second, y['dwell_block_sizes'])
        grids[str(k)] = dict(steps=x['steps'], blocks=y['dwell_block_sizes'],
                            nx_before=x['nx'], nx_after=y['nx'])
    if not grids:
        raise ValueError('No dwell comparison')
    summary = dict(grids=grids, objective_change=b['objective']-a['objective'])
    for name, plan in [('before', a), ('after', b)]:
        dwell = [r for r in plan['intervals'] if r['method']=='fixed_mode_dwell']
        summary[name] = {k:sum(r[k] for r in dwell) for k in (*TIMERS, 'objective')}
    summary['cpu_reduction_fraction'] = 1. - b['total_cpu_s']/a['total_cpu_s']
    return summary


def predictor_cost(plan, directory):
    # Both backends must use the same initial vector (checked by check_plans).
    # Bind each non-default seed to a strict, independently checked solve.
    pending = {row['index']:row for row in plan['intervals'] if 'seed_file_sha256' in row}
    records = []
    if directory is not None:
        for path in sorted(directory.glob('*/planning.json')):
            source = read_json(path)
            same(plan, source, [key for key in (*FIELDS, 'strict', 'independent_tolerance')
                                if key != 'backend'])
            for row in source['intervals']:
                k = row['index']
                target = pending.pop(k, None)
                if target is None or 'seed_file_sha256' in row or not row['passed']:
                    raise ValueError('Unexpected predictor')
                same(row, target, (*COMPARABLE[:8], 'method','structure','candidates'))
                for field in ('work_form','integration_scale','tight_work','analytic_work'):
                    if row.get(field) != target.get(field):
                        raise ValueError('Predictor changed the contact equations')
                artifact = path.parent/f'interval{k}.npz'
                result = load_interval(artifact, row['endpoints_sha256'])
                check_update(source, row, result)
                residuals = list(row['independent']['residuals'].values())
                if (digest(artifact) != target['seed_file_sha256'] or not row['independent']['passed']
                        or result.objective != row['objective'] or result.primal_residual != row['primal']
                        or not np.isfinite(residuals).all() or max(residuals) > 2e-5
                        or any(not np.isfinite(row[t]) or row[t]<0 for t in TIMERS)):
                    raise ValueError('Unverified predictor')
                records.append(dict(index=k, backend=source['backend'], objective=row['objective'],
                                    sha256=target['seed_file_sha256'], **{t:row[t] for t in TIMERS}))
    if pending:
        raise ValueError('Missing predictor cost')
    return dict(records=records, **{t:sum(row[t] for row in records) for t in TIMERS})


def audit(base, compact, task, *, predictors=None, traces=True):
    results = {}
    for key, path in [('before',base), ('after',compact)]:
        results[key] = compare(path/'ci-ddp-merit', path/'ipopt', task, traces=traces)
    init = predictor_cost(read_json(compact/'ipopt/planning.json'), predictors)
    results['shared_initialization'] = init
    results['dwell'] = {}
    for method in ('ci-ddp-merit', 'ipopt'):
        first, second = base/method, compact/method
        x,y = [read_json(path/'replay/result.json')['native'] for path in (first, second)]
        same(x,y,('case_id','initial_pose_sha256','compiled_model_sha256',
                  'controller_configuration','engine_version','timestep'))
        results['dwell'][method] = paired_dwell(first, second)
        for label in ('before','after'):
            trial = results[label][method]
            trial['including_initialization'] = {k:trial['charged_times'][k]+init[k] for k in TIMERS}
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', choices=('panel','box','assembly'), required=True)
    parser.add_argument('--base', type=Path, required=True)
    parser.add_argument('--compact', type=Path, required=True)
    parser.add_argument('--predictors', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = audit(args.base, args.compact, args.task, predictors=args.predictors)
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output/'summary.json',results)
    for name,path in [('before',args.base),('after',args.compact)]:
        write_intervals(args.output/f'{name}.csv',path/'ci-ddp-merit',path/'ipopt')
