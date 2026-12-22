"""Recheck archived PMI intervals or solve the SCC extension at the same boundaries."""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np

from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_recording import load_interval, save_interval, write_json
from contact_transfer.full_trajectory import interval_contacts, solve_interval
from contact_transfer.full_validation import native_root_arm, numeric_contact, validate_interval
from export_full_recording import load_recorded_plan


ARCHIVE = Path('docs/validation/pmi-native/data')
ROOT = Path('docs/validation/realization/rerank')
SCHEME = 'contact_pmi_scc'


def inspect_plan(problem, result, contacts):
    """Use the recorded states and impulses, never the solver's residual readout."""
    check = validate_interval(problem,result,contacts,audit_work=True)
    system = problem.system
    peaks = dict(mid_tangent_mm_s=0., end_tangent_mm_s=0., mid_normal_mm_s=0.,
                 end_normal_mm_s=0., absolute_point_work_J=0., duality_error_J=0.)
    samples = 0
    for k,h in enumerate(result.dt):
        q,qn = result.q[k:k+2]
        v,vn = result.v[k:k+2]
        w = (v+vn)/2
        for arm,qs,vs in zip(problem.robots,system.q_slices,system.v_slices):
            _,w[vs] = native_root_arm(arm,q[qs],qn[qs],v[vs],vn[vs],h)
        for c in contacts:
            if c.capability.kind!='P' or c.robot_index is None or k not in c.sticking_steps:
                continue
            impulse = result.impulses[c.name][k]
            J = numeric_contact(problem,c,q)[1]
            mid = J@w
            end = numeric_contact(problem,c,qn)[1]@vn
            work = impulse@mid
            values = (1e3*np.linalg.norm(mid[:2]),1e3*np.linalg.norm(end[:2]),
                      1e3*abs(mid[2]),1e3*abs(end[2]),abs(work),abs(work-w@(J.T@impulse)))
            for name,value in zip(peaks,values,strict=True):
                peaks[name] = max(peaks[name],float(value))
            samples += 1
    cross = validate_interval(problem,replace(result,configuration_update=SCHEME),contacts)
    return dict(scheme=result.configuration_update,method=result.objective_mode,
                motion_cost=result.objective,duration_s=float(result.dt.sum()),
                independent=check,sticking_robot_point_cells=samples,peaks=peaks,
                passes_scc=cross['passed'],scc={k:v for k,v in cross['residuals'].items()
                                               if k.startswith('scc_')})


def compare(problem, keys, idx, args):
    folder = ARCHIVE/{1:'sylvester',2:'syl-refresh'}[idx]
    path = folder/f'interval{idx}.npz'
    left,right = keys[idx:idx+2]
    identity = sha256(np.stack([left.q,right.q]).astype('<f8').tobytes()).hexdigest()
    seed = load_interval(path,identity)
    contacts = interval_contacts(problem,idx,left,len(seed.dt))
    row = dict(index=idx,steps=len(seed.dt),endpoints_sha256=identity,
               seed_sha256=sha256(path.read_bytes()).hexdigest(),
               before=inspect_plan(problem,seed,contacts))
    if not row['before']['independent']['passed']:
        raise ValueError('Archived solution failed its own checks')
    target = args.output/f'interval{idx}.npz'
    if not args.verify:
        settings = scenario_solver_settings(solver_cpu_seconds=420.)
        exact = args.mode=='motion_cost'
        opts = {'ipopt.mu_strategy':'monotone','ipopt.mu_init':1.e-6}
        if not exact:
            opts.update({'ipopt.hessian_approximation':'limited-memory',
                         'ipopt.limited_memory_max_history':12})
        settings = replace(settings,interval_backend='ipopt',max_iterations=65 if exact else 120,
                           options={**settings.options,**opts})
        start = perf_counter()
        result,_,_ = solve_interval(problem,idx,left,right,settings,steps=len(seed.dt),
            initial_guess=seed,configuration_update=SCHEME,matched_integration=True,
            timings=row,objective_mode=args.mode)
        row['solve_wall_s'] = perf_counter()-start
        save_interval(target,result,identity)
    result = load_interval(target,identity)
    if (result.configuration_update!=SCHEME or result.objective_mode!=args.mode
            or len(result.dt)!=len(seed.dt)
            or max(np.max(abs(result.q[i]-key.q)) for i,key in ((0,left),(-1,right)))>2.e-5):
        raise ValueError('Unexpected configuration, horizon or boundaries')
    row['after'] = inspect_plan(problem,result,contacts)
    if not row['after']['independent']['passed']:
        raise ValueError('Independent SCC validation failed')
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--indices',type=int,nargs='+',choices=[1,2],default=[1,2])
    ap.add_argument('--mode',choices=['feasibility','motion_cost'],default='feasibility')
    ap.add_argument('--verify',action='store_true',help='Re-audit serialized states only')
    args = ap.parse_args()
    if not args.verify:
        args.output.mkdir(parents=True,exist_ok=False)
    with TemporaryDirectory() as tmp:
        p,keys,*_ = load_recorded_plan(ROOT,'panel',model_directory=Path(tmp)/'models')
        for idx in args.indices:
            row = compare(p,keys,idx,args)
            if not args.verify:
                write_json(args.output/f'comparison{idx}.json',row)
            for stage in ['before','after']:
                r = row[stage]
                print(idx,stage,'SCC',r['passes_scc'],r['peaks'],r['scc'],flush=True)


if __name__=='__main__':
    main()
