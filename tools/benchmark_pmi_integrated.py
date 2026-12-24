"""Re-solve complete strict PMI sequences with and without exact derivative reuse."""
import argparse
import math
from contextlib import nullcontext
from pathlib import Path

import casadi as ca

from audit_pmi_tasks import check_plans, compare
from audit_pmi_dwell import check_expansion
from benchmark_sequence import DEFAULT_ROOT, parse_args, solve_intervals
from benchmark_strict_pmi import METHODS, sequence_args, validate_protocol
from collect_pmi_sequence import assemble
from contact_transfer import derivative_cache
from contact_transfer.full_recording import load_interval, write_json
from export_full_recording import load_recorded_plan
from report_sequences import digest, read_json, same
from replay_sequence import check_update, replay

PASSES = ('cold', 'warm', 'disabled')
PROTOCOL = Path('docs/validation/pmi-integrated/protocol.json')


def profiles(task, config):
    validate_protocol(task, config)
    if 'shards' in config:
        shards = config['shards']
        expected = sorted(k for group in config['batches'] for k in group['indices'])
        if not all(shards) or sorted(k for shard in shards for k in shard) != expected:
            raise ValueError('Invalid shard partition')
    if any('predictor' in group for group in config['batches']):
        raise ValueError('Only independent initialization is supported')
    return {k: dict(group, indices=[k]) for group in config['batches'] for k in group['indices']}


def run_shard(task, config, method, out, indices, *, control_first=False):
    """Share only the read-only task inputs and exact AD functions within a shard."""
    groups = profiles(task, config)
    if not indices or len(set(indices)) != len(indices) or not set(indices) <= groups.keys():
        raise ValueError('Expected unique interval indices in the protocol')
    out.mkdir(exist_ok=False, parents=True)
    order = ('cold', 'disabled', 'warm') if control_first else PASSES
    write_json(out/'run.json', dict(task=task, config=config, backend=method, indices=indices, order=order))
    recorded = load_recorded_plan(DEFAULT_ROOT, task, model_directory=out/'models')
    previous = ca.GlobalOptions.getMaxNumDir()
    try:
        with derivative_cache(len(indices)) as cache:
            for label in order:
                with derivative_cache(0) if label == 'disabled' else nullcontext():
                    for k in indices:
                        path = out/label/str(k)
                        args = parse_args(sequence_args(task, method, path, **groups[k]))
                        report = list(solve_intervals(args, recorded=recorded))[-1]
                        row, = report['intervals']
                        if not row['passed']:
                            raise RuntimeError(row['error'])
                        print(label, method, k, row.get('derivative_cache'), row['total_cpu_s'], flush=True)
            if cache.misses != cache.hits or cache.evictions or cache.bypasses:
                raise RuntimeError('Unexpected derivative cache counters')
    finally:
        ca.GlobalOptions.setMaxNumDir(previous)


def verify_profile(row, group, method):
    for key, default in (('work_form', 'direct'), ('integration_scale', 1.),
                         ('tight_work', False), ('analytic_work', False), ('small_barrier', False)):
        if row.get(key, default) != group.get(key, default):
            raise ValueError(f'Changed profile {key}')
    expected = group.get('ipopt_predictor_iterations') if method == 'ipopt' else None
    if row.get('ipopt_predictor', {}).get('limit') != expected or 'seed_file_sha256' in row:
        raise ValueError('Changed independent initialization')


def verify_pass(folder, task, config, method, label, cold=None):
    """Bind every time measurement to the same complete, independently validated solution."""
    groups = profiles(task, config)
    plan = read_json(folder/'planning.json')
    rows = plan['intervals']
    if (plan['configuration_update'] != 'contact_pmi_scc_centered'
            or plan['budget'] != 420. or plan['derivatives'] != 'implicit-sx'
            or plan['seed'] != 'archived_motion' or plan['acceptance'] != 2e-6
            or not plan['planned'] or not plan.get('strict') or plan['policy'] != 'compact'
            or plan['task'] != task or plan['backend'] != method or plan['max_num_dir'] != 16
            or plan['independent_tolerance'] != 2.e-5 or plan['initial_max_motion_iterations'] != 240
            or [r['index'] for r in rows] != sorted(groups)
            or [r['index'] for r in rows if r['method'] == 'fixed_mode_dwell'] != sorted(config['dwell'])):
        raise ValueError('Wrong strict PMI protocol')
    if (label == 'cold') != (cold is None):
        raise ValueError('Repeats require a cold reference')
    if cold is not None:
        check_plans(cold, plan)
    expected = {'cold':'miss', 'warm':'hit', 'disabled':'disabled'}[label]
    for row in rows:
        k = row['index']
        path = folder/f'interval{k}.npz'
        result = load_interval(path, row['endpoints_sha256'])
        check_update(plan, row, result)
        verify_profile(row, groups[k], method)
        if (not row['passed'] or row['failed_attempts'] or not row['independent']['passed']
                or not all(0 <= v <= plan['independent_tolerance'] for v in row['independent']['residuals'].values())
                or row['solution_sha256'] != digest(path) or row['objective'] != result.objective
                or row['primal'] != result.primal_residual or len(result.dt) != row['steps']
                or result.continuation['motion_iterations'] != row['iterations']):
            raise ValueError(f'Invalid interval {k}')
        if cold is not None:
            base = cold['intervals'][k]
            same(base, row, ('solution_sha256','iterations','initial_sha256','objective','structure'))
        if row['method'] == 'fixed_mode_dwell':
            check_expansion(result, row.get('dwell_block_sizes'))
        if row['method'] == 'motion_cost':
            lookup, build = row['derivative_lookup_cpu_s'], row['derivative_build_cpu_s']
            if (row['derivative_cache'] != expected or not 0 <= lookup+build <= row['solver_cpu_s']
                    or not (lookup == 0 if label == 'disabled' else lookup > 0)
                    or not (build == 0 if label == 'warm' else build > 0)
                    or (label == 'disabled' and row['derivative_key'] is not None)
                    or (label != 'disabled' and len(row['derivative_key'] or '') != 64)
                    or (label == 'warm' and row['derivative_key'] != base['derivative_key'])):
                raise ValueError(f'Invalid derivative reuse at {k}')
        elif 'derivative_cache' in row:
            raise ValueError('Global derivative shortcut cannot count as a hit')
    for key in ('total_cpu_s','solver_cpu_s','total_wall_s','solver_wall_s'):
        if (not all(math.isfinite(r[key]) and r[key] >= 0 for r in rows)
                or sum(r[key] for r in rows) != plan[key] or plan['accepted_times'][key] != plan[key]):
            raise ValueError(f'Invalid timing {key}')
    if plan['objective'] != sum(r['objective'] for r in rows):
        raise ValueError('Invalid total cost')
    return plan


def collect_shards(task, config, method, shards, output):
    groups = profiles(task, config)
    by_index = {}
    for shard in shards:
        spec = read_json(shard/'run.json')
        if (spec['task'] != task or spec['backend'] != method or
                tuple(spec['order']) not in (PASSES, ('cold','disabled','warm'))):
            raise ValueError('Incompatible trial')
        settings = profiles(task, spec['config'])
        for k in spec['indices']:
            if k in by_index or k not in groups or groups[k] != settings[k]:
                raise ValueError('Overlapping or inconsistent trials')
            by_index[k] = shard
    if by_index.keys() != groups.keys():
        raise ValueError('Missing interval')
    for label in PASSES:
        assemble([by_index[k]/label/str(k) for k in sorted(groups)], output/label/method)


def audit(out, task, config, *, physical=True, traces=True):
    plans, metrics = {}, {}
    for label in PASSES:
        plans[label] = {}
        for method in METHODS:
            plan = verify_pass(out/label/method, task, config, method, label,
                               plans['cold'].get(method))
            plans[label][method] = plan
            metrics.setdefault(method, {})[label] = dict(
                **{k:plan[k] for k in ('total_cpu_s','solver_cpu_s','total_wall_s','objective')},
                **{k:sum(r.get(k, 0.) for r in plan['intervals'])
                   for k in ('derivative_build_cpu_s','derivative_lookup_cpu_s')},
                hits=sum(r.get('derivative_cache') == 'hit' for r in plan['intervals']))
        check_plans(*plans[label].values())
        for a, b in zip(*[p['intervals'] for p in plans[label].values()], strict=True):
            if a.get('derivative_key') != b.get('derivative_key'):
                raise ValueError('Different NLP graphs across methods')
    result = dict(task=task, timings=metrics)
    if physical:
        result['cold_replay'] = compare(*(out/'cold'/m for m in METHODS), task, traces=traces)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=PROTOCOL)
    parser.add_argument('--task', default='assembly')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plan-only', action='store_true')
    args = parser.parse_args()
    config = read_json(args.protocol)[args.task]
    groups = profiles(args.task, config)
    out = args.output
    out.mkdir(exist_ok=False, parents=True)
    write_json(out/'protocol.json', {args.task:config})
    for method in METHODS:
        shards = []
        for j, group in enumerate(config.get('shards', [sorted(groups)])):
            path = out/'runs'/method/str(j)
            run_shard(args.task, config, method, path, group, control_first=bool(j % 2))
            shards.append(path)
        collect_shards(args.task, config, method, shards, out)
    report = audit(out, args.task, config, physical=False)
    if not args.plan_only:
        for m in METHODS:
            path = out/'cold'/m
            replay(DEFAULT_ROOT, path, path/'replay', torque_integration='pmi_root_eigen',
                   release_duration_s=.12)
        report = audit(out, args.task, config)
    write_json(out/'summary.json', report)


if __name__ == '__main__':
    main()
