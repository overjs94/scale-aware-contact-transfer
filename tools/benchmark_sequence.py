"""Matched full-sequence benchmark. Only the certified keyframes are reused."""
from dataclasses import replace
from pathlib import Path
import argparse
import hashlib
import time

import numpy as np

from contact_transfer.full_recording import save_interval, write_json
from contact_transfer.trajectory import interval_structure
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_trajectory import solve_interval
from contact_transfer.optimization import INTERVAL_BACKENDS, INTERVAL_POLICIES
from contact_transfer.discretization import SCHEMES
from contact_transfer.equation_contract import literal_integration
from export_full_recording import load_recorded_plan


DEFAULT_ROOT = Path('docs/validation/short-tip/plans')


def solve_intervals(args):
    """Yield after each interval so paired runs can alternate solver order."""
    out = args.output
    out.mkdir(parents=True,exist_ok=False)
    p, keys, old, _, _ = load_recorded_plan(args.root,args.task,model_directory=out/'models')
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    settings = replace(scenario_solver_settings(solver_cpu_seconds=args.budget),
                       interval_backend=args.backend, interval_policy=args.policy)
    summary = dict(task=args.task, backend=args.backend, policy=args.policy,
                   input_report_sha256=hashlib.sha256((args.root/args.task/'full/result.json').read_bytes()).hexdigest(),
                   seed=settings.interval_seed, keyframes=len(keys), budget=args.budget,
                   intervals=[], planned=False)
    update=getattr(args,'update',None)
    if update is not None:
        summary.update(configuration_update=update,fixed_sites=True)
    indices=list(range(len(keys)-1))
    if args.indices is not None:
        if not args.indices or not set(args.indices).issubset(indices):
            raise ValueError('Invalid interval indices')
        indices=sorted(set(args.indices))
    for k in indices:
        left,right=keys[k:k+2]
        row = dict(index=k, start=left.phase, end=right.phase, steps=len(old[k].dt),
                   endpoints_sha256=hashlib.sha256(np.stack([left.q,right.q]).astype('<f8').tobytes()).hexdigest(),
                   passed=False)
        print('Start', k, left.phase, right.phase, flush=True)
        wall,cpu = time.perf_counter(),time.process_time()
        try:
            result,contacts,check = solve_interval(p,k,left,right,settings,steps=row['steps'],timings=row,
                configuration_update=update,matched_integration=update is not None)
            row.update(total_cpu_s=time.process_time()-cpu,total_wall_s=time.perf_counter()-wall)
            if update is not None:
                row.update(actual_update=result.configuration_update,
                           literal=literal_integration(p,result))
            if not check['passed'] or max(np.max(abs(result.q[j]-key.q))
                                         for j,key in ((0,left),(-1,right)))>2e-5:
                raise ValueError('Boundary or independent validation failure')
            if args.policy=='transcribe' and (result.continuation['initial_seed']!='smooth'
                                               or 'initial_sha256' not in row):
                raise ValueError('Expected a fresh transcription')
            save_interval(out/f'interval{k}.npz',result,row['endpoints_sha256'])
            row.update(objective=result.objective, method=result.objective_mode,
                       duration_s=float(result.dt.sum()), primal=result.primal_residual,
                       candidates=[c.name for c in contacts], independent=check, passed=True,
                       structure=result.continuation.get('structure',interval_structure(contacts,len(result.dt))))
        except Exception as e:
            row.update(total_cpu_s=time.process_time()-cpu,total_wall_s=time.perf_counter()-wall,
                       error=f'{type(e).__name__}: {e}')
        print(k,row['passed'],round(row['total_cpu_s'],3),row.get('objective'),row.get('error','')[:220],flush=True)
        summary['intervals'].append(row)
        write_json(out/'planning.json',summary)
        yield row
    rows=summary['intervals']
    summary.update(planned=len(rows)==len(keys)-1 and all(r['passed'] for r in rows),total_cpu_s=sum(r['total_cpu_s'] for r in rows),
                   total_wall_s=sum(r['total_wall_s'] for r in rows))
    if summary['planned']:
        summary['objective']=sum(r['objective'] for r in rows)
    write_json(out/'planning.json',summary)
    yield summary


def solve_sequence(args):
    return list(solve_intervals(args))[-1]


def paired_sequence(args):
    if args.indices is not None:
        raise ValueError('The paired protocol requires a complete sequence')
    methods=('ipopt','ci-ddp')
    streams=[solve_intervals(argparse.Namespace(**{**vars(args),'backend':m,'output':args.output/m}))
             for m in methods]
    k=0
    while True:
        pair={}
        for i in (range(2) if k%2==0 else (1,0)):
            print(methods[i],flush=True)
            pair[i]=next(streams[i])
        a,b=pair.values()
        if 'planned' in a:
            return a['planned'] and b['planned']
        for field in ('index','steps','endpoints_sha256','initial_sha256','nx','ng'):
            if a.get(field)!=b.get(field):
                raise ValueError(f'Unmatched {field} at {k}')
        k+=1


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--task',choices=('panel','box','assembly'),required=True)
    parser.add_argument('--update',choices=SCHEMES,
                        help='Matched integration study with fixed contact sites and common smooth seeds')
    parser.add_argument('--backend',choices=[m for m in (*INTERVAL_BACKENDS,'pair') if m!='inherit'],required=True)
    parser.add_argument('--policy',choices=INTERVAL_POLICIES,default='transcribe')
    parser.add_argument('--budget',type=float,default=600.)
    parser.add_argument('--indices',type=int,nargs='+',help='Fresh independent repeats, never a full trial by themselves')
    args=parser.parse_args()
    if args.backend=='pair':
        raise SystemExit(0 if paired_sequence(args) else 1)
    trial=solve_sequence(args)
    raise SystemExit(0 if all(row['passed'] for row in trial['intervals']) else 1)
