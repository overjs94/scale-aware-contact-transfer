"""Cold, repeated and cache-disabled matched solves for one archived panel interval."""
import argparse
from hashlib import sha256
import json
from statistics import mean
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory

import casadi as ca
import numpy as np

from contact_transfer import derivative_cache
from contact_transfer.full_recording import write_json
from compare_pmi_contacts import ROOT, compare, load_recorded_plan


def check_pair(folder, row, baseline, reference, index):
    """Fail even a successful solve on mismatched inputs or changed decisions."""
    for key in ('initial_sha256', 'seed_sha256', 'endpoints_sha256', 'structure',
                'nx', 'ng', 'solver', 'steps', 'iterations'):
        if row[key] != baseline[key]:
            raise ValueError(f'Changed {key}')
    if abs(row['after']['motion_cost'] - baseline['after']['motion_cost']) > 1.e-10:
        raise ValueError('Changed objective')
    name = f'interval{index}.npz'
    with np.load(folder/name) as a, np.load(reference/name) as b:
        if set(a.files) != set(b.files):
            raise ValueError('Changed decision fields')
        for key in a.files:
            if key != 'metadata_json':
                np.testing.assert_allclose(a[key], b[key], rtol=0., atol=1.e-9, err_msg=key)


def schedule(order):
    pair = ['hit', 'disabled'] if order == 'A' else ['disabled', 'hit']
    return ['miss', *pair, *reversed(pair)]


def benchmark(args):
    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    index = args.index
    with TemporaryDirectory() as tmp, derivative_cache(1) as cache:
        problem, keys, *_ = load_recorded_plan(ROOT, 'panel', model_directory=Path(tmp)/'models')
        for trial, expected in enumerate(schedule(args.order)):
            folder = output/str(trial)
            folder.mkdir()
            options = argparse.Namespace(scheme='contact_pmi_scc_centered', mode='motion_cost',
                                         verify=False, derivatives='implicit-sx',
                                         backend=args.backend, output=folder)
            with derivative_cache(0) if expected == 'disabled' else nullcontext():
                row = compare(problem, keys, index, options)
            write_json(folder/f'comparison{index}.json', row)
            if not row['accepted'] or not row['after']['passes_scc']:
                raise RuntimeError(row.get('rejection', 'Independent SCC check failed'))
            if row['derivative_cache'] != expected:
                raise RuntimeError(f"Expected {expected}, got {row['derivative_cache']}")
            if not trial:
                baseline = row
            else:
                if expected == 'hit' and row['derivative_key'] != baseline['derivative_key']:
                    raise ValueError('Changed graph signature')
                check_pair(folder, row, baseline, output/'0', index)
            print(trial, expected, row['solver_cpu_s'], row['solve_wall_s'], flush=True)
        if (cache.misses, cache.hits, cache.bypasses, cache.evictions) != (1, 2, 0, 0):
            raise RuntimeError('Unexpected reuse counters')


def averages(trials):
    metrics = ('derivative_lookup_cpu_s', 'derivative_build_cpu_s', 'solver_cpu_s',
               'solver_wall_s', 'solve_wall_s')
    return {status: {k: mean(t[k] for t in trials if t['derivative_cache'] == status)
                     for k in metrics} for status in ('miss', 'hit', 'disabled')}


def summarize(root, index):
    """Recheck all runs and retain individual timings and plan digests."""
    report = {}
    for backend in ('ci-ddp-merit', 'ipopt'):
        trials = []
        reference = root/f'{backend}-A/0'
        baseline = json.loads((reference/f'comparison{index}.json').read_text())
        for order in ('A', 'B'):
            for number, status in enumerate(schedule(order)):
                folder = root/f'{backend}-{order}'/str(number)
                row = json.loads((folder/f'comparison{index}.json').read_text())
                if (row['solver']['backend'] != backend or row['derivative_cache'] != status
                        or not row['accepted'] or not row['after']['independent']['passed']
                        or not row['after']['passes_scc']):
                    raise ValueError(f'Invalid trial {folder}')
                check_pair(folder, row, baseline, reference, index)
                plan = (folder/f'interval{index}.npz').read_bytes()
                trial = {k: v for k, v in row.items() if k.endswith('_s') or k.startswith('derivative_')}
                trial.update(order=order, number=number, plan_sha256=sha256(plan).hexdigest(),
                             iterations=row['iterations'], cost=row['after']['motion_cost'],
                             scc=row['after']['scc'], validated=True)
                trials.append(trial)
        common = {k: baseline[k] for k in ('index', 'solver', 'steps', 'initial_sha256',
                                           'seed_sha256', 'endpoints_sha256', 'nx', 'ng', 'structure')}
        report[backend] = dict(problem=common, trials=trials, means=averages(trials))
    write_json(root/f'reuse{index}.json', report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=['ci-ddp-merit', 'ipopt'])
    parser.add_argument('--order', choices=['A', 'B'])
    parser.add_argument('--summarize', action='store_true', help='Aggregate four runs under --output')
    parser.add_argument('--index', type=int, choices=[1, 2, 3, 4], default=4)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.summarize:
        if args.backend or args.order:
            parser.error('Do not select a backend or order when summarizing')
        return summarize(args.output, args.index)
    if not (args.backend and args.order):
        parser.error('A trial needs --backend and --order')
    previous = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        benchmark(args)
    finally:
        ca.GlobalOptions.setMaxNumDir(previous)


if __name__ == '__main__':
    main()
