"""Run interleaved, serial repeats against previously executed lift plans.

The order reverses every round. These are optimizer measurements only.
A repeat is never counted as another execution in the simulator.
"""
import argparse
from pathlib import Path
from statistics import median

from contact_transfer.full_recording import write_json
from contact_transfer.transfer_lift import setup, optimize_lift
from report_sequences import validate_trial, check_pair, same, compare_decisions
from run_sequence import SUPPORT


def repeat(root, output, methods, rounds):
    if rounds < 2 or len(set(methods)) != len(methods) or len(methods) < 2:
        raise ValueError('Use at least two rounds and two distinct solvers')
    trials = {}
    for case in SUPPORT:
        for method in methods:
            data = validate_trial(root / f'{case}-{method}', case, method)
            if method == methods[0]:
                first = data
            else:
                check_pair(first, data)
                same(first, data, ('config', 'budget', 'support_tools'))
            trials[case, method] = data
    output.mkdir(exist_ok=False, parents=True)
    records = []
    for r in range(rounds):
        order = methods[::-1] if r % 2 else methods
        for case, support in SUPPORT.items():
            for method in order:
                name = f'{case}-{method}'
                folder = output / str(r) / name
                folder.mkdir(parents=True)
                ref = trials[case, method]
                print('Round', r, name, flush=True)
                problem = setup(folder, support, ref['config'])
                optimize_lift(problem, method, folder, budget=ref['budget'])
                current = validate_trial(folder, case, method)
                same(ref, current, ('config', 'budget', 'support_tools'))
                check_pair(ref, current)
                if abs(ref['objective']-current['objective']) > 1e-6:
                    raise ValueError('Different objective on repeat')
                delta = compare_decisions(root/name, folder, len(current['intervals']))
                records.append(dict(round=r, case=case, method=method,
                                    total_cpu_s=current['total_cpu_s'],
                                    total_wall_s=current['total_wall_s'],
                                    solver_cpu_s=current['solver_cpu_s'],
                                    objective=current['objective'],
                                    max_abs_decision_delta=delta))
                write_json(output/'records.json', records)
    summary = {f'{case}-{method}': {key: median(row[key] for row in records
                       if (row['case'],row['method'])==(case,method))
                       for key in ('solver_cpu_s','total_cpu_s','total_wall_s','objective')}
                       for case,method in trials}
    write_json(output/'summary.json', dict(rounds=rounds, medians=summary, records=records))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, required=True)
    cli.add_argument('--output', type=Path, required=True)
    cli.add_argument('--methods', nargs='+', default=['ipopt','ci-ddp'])
    cli.add_argument('--rounds', type=int, default=2)
    args = cli.parse_args()
    repeat(args.root, args.output, args.methods, args.rounds)
