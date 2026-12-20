"""Assemble an auto-policy trial from disjoint full and reduced solves.

A deterministic phase mask is supplied before assessment. Never substitute
another method for a failed solve. replay_sequence rechecks every interval.
"""
import argparse
import json
from pathlib import Path
import shutil

from contact_transfer.full_recording import load_interval,write_json


def combine(motion,rest,out):
    a,b=(json.loads((p/'planning.json').read_text()) for p in (motion,rest))
    if any(a[k]!=b[k] for k in ('task','backend','keyframes','seed')):
        raise ValueError('Different task, solver, key count or seed')
    if b['policy']!='auto':
        raise ValueError('Expected the declared fixed-mode solves')
    n=a['keyframes']-1
    stationary={r['index'] for r in b['intervals']}
    records=[]
    for i in range(n):
        d,src=(b,rest) if i in stationary else (a,motion)
        rows=[r for r in d['intervals'] if r['index']==i]
        if len(rows)!=1 or not rows[0]['passed']:
            raise ValueError(f'Missing or rejected interval {i}')
        row=rows[0].copy()
        row['budget']=d['budget']
        file=src/f'interval{i}.npz'
        r=load_interval(file,row['endpoints_sha256'])
        if r.objective_mode!=row['method'] or r.objective!=row['objective']:
            raise ValueError('Interval metadata mismatch')
        if r.continuation.get('interval_backend',d['backend']) != d['backend']:
            raise ValueError('Backend mismatch')
        if (i in stationary)!=(r.objective_mode in ('fixed_mode_dwell','fixed_mode_retreat')):
            raise ValueError('Wrong formulation for the preselected phase mask')
        if r.objective_mode=='motion_cost' and r.continuation.get('initial_seed')!=a['seed']:
            raise ValueError('Mismatched initialization')
        records.append((file,row))
    out.mkdir(parents=True,exist_ok=False)
    for f,_ in records:
        shutil.copyfile(f,out/f.name)
    rows=[r for _,r in records]
    plan={k:a[k] for k in ('task','backend','keyframes','seed')}
    plan.update(policy='auto',planned=True,intervals=rows,stationary=sorted(stationary),
                objective=sum(r['objective'] for r in rows),
                total_cpu_s=sum(r['total_cpu_s'] for r in rows),
                total_wall_s=sum(r['total_wall_s'] for r in rows))
    write_json(out/'planning.json',plan)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for field in ('motion','rest','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args=parser.parse_args()
    combine(args.motion,args.rest,args.output)
