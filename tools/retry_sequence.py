"""Reassemble a complete benchmark after timed-out intervals are solved independently.

Only the CPU limit may increase. Keep the full unsuccessful rows and charge
their time. Do not mix solvers, warm-start from a failed iterate or replace a
successful interval. replay_sequence.py revalidates the resulting trajectories.
"""
import argparse
from pathlib import Path
import shutil

import numpy as np

from contact_transfer.full_recording import load_interval, write_json
from report_sequences import read_json, same
from replay_sequence import check_update


def merge_timeouts(first, retries, out):
    plan = read_json(first/'planning.json')
    rows = plan['intervals']
    if (not retries or plan['planned'] or plan.get('retry_budget') is not None
            or [r['index'] for r in rows] != list(range(plan['keyframes']-1))):
        raise ValueError('Expected all initial attempts including a timeout')
    failed = {r['index'] for r in rows if not r['passed']}
    sources = {r['index']:first for r in rows if r['passed']}
    for folder in retries:
        attempt = read_json(folder/'planning.json')
        same(plan,attempt,('task','backend','policy','keyframes','seed','input_report_sha256',
                           'fixed_sites','configuration_update'))
        limit = attempt['budget']
        if not np.isfinite(limit) or limit <= plan['budget'] or plan.setdefault('retry_budget',limit)!=limit:
            raise ValueError('Expected a single larger retry budget')
        for row in attempt['intervals']:
            k = row['index']
            if k not in failed or not row['passed'] or 'retry' in row:
                raise ValueError('Only successful repeats of failed intervals are allowed')
            original = rows[k]
            if 'CPU budget exhausted' not in original['error']:
                raise ValueError('Only CPU timeouts may be retried')
            same(original,row,('index','start','end','steps','endpoints_sha256','initial_sha256','nx','ng'))
            row['retry'] = dict(failed_attempt=original, budget=limit)
            for field in ('total_cpu_s','total_wall_s','solver_cpu_s','solver_wall_s'):
                row['retry'][field] = row[field]
                row[field] += original[field]
            rows[k] = row
            sources[k] = folder
            failed.remove(k)
    if failed:
        raise ValueError('Incomplete retries')
    for row in rows:
        k = row['index']
        result = load_interval(sources[k]/f'interval{k}.npz',row['endpoints_sha256'])
        check_update(plan,row,result)
        if result.objective != row['objective'] or len(result.dt)!=row['steps']:
            raise ValueError('Interval mismatch')
    out.mkdir(parents=True,exist_ok=False)
    for k, directory in sources.items():
        shutil.copyfile(directory/f'interval{k}.npz', out/f'interval{k}.npz')
    plan.update(planned=True)
    for key in ('objective','total_cpu_s','total_wall_s'):
        plan[key] = sum(r[key] for r in rows)
    write_json(out/'planning.json',plan)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('retries',type=Path,nargs='+')
    args = parser.parse_args()
    merge_timeouts(args.first,args.retries,args.output)
