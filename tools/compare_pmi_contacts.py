"""Recheck archived PMI intervals or solve the SCC extension at the same boundaries."""
import argparse
from contextlib import nullcontext
from dataclasses import replace
from hashlib import sha256
import json
import multiprocessing
import signal
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import casadi as ca
import numpy as np

from contact_transfer.discretization import scheme
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_recording import load_interval, save_interval, write_json
from contact_transfer.full_trajectory import interval_contacts, solve_interval
from contact_transfer.full_validation import native_root_arm, numeric_contact, validate_interval
from contact_transfer.optimization import INTERVAL_DERIVATIVES, STAGEWISE_BACKENDS
from contact_transfer.trajectory import chart_active
from export_full_recording import load_recorded_plan


ARCHIVE = Path('docs/validation/pmi-native/data')
ROOT = Path('docs/validation/realization/rerank')
SCHEME = 'contact_pmi_scc'


def inspect_plan(problem, result, contacts, target=SCHEME):
    """Use the recorded states and impulses, never the solver's residual readout."""
    check = validate_interval(problem,result,contacts,audit_work=True)
    system = problem.system
    rule = scheme(result.configuration_update)
    peaks = dict(mid_tangent_mm_s=0., end_tangent_mm_s=0., mid_normal_mm_s=0.,
                 end_normal_mm_s=0., absolute_point_work_J=0., duality_error_J=0.)
    samples = 0
    for k,h in enumerate(result.dt):
        q,qn = result.q[k:k+2]
        v,vn = result.v[k:k+2]
        w = (v+vn)/2
        qf = q.copy()
        if rule.centered or rule.joint_secant:
            qf[system.object_q] = problem.task_definition.object.integrate(
                q[system.object_q],h*w[system.object_v]/2)
        for arm,qs,vs in zip(problem.robots,system.q_slices,system.v_slices):
            if rule.joint_secant:
                w[vs] = (qn[qs]-q[qs])/h
            else:
                _,w[vs] = native_root_arm(arm,q[qs],qn[qs],v[vs],vn[vs],h,centered=rule.centered)
            if rule.centered or rule.joint_secant:
                qf[qs] = (q[qs]+qn[qs])/2
        for c in contacts:
            if c.capability.kind!='P' or c.robot_index is None or k not in c.sticking_steps:
                continue
            impulse = result.impulses[c.name][k]
            J = numeric_contact(problem,c,qf)[1]
            Jn = numeric_contact(problem,c,qn)[1]
            if rule.joint_secant and c.name in result.contact_coordinate_charts and chart_active(c,k):
                J = (numeric_contact(problem,c,q)[1]+4*J+Jn)/6
            mid = J@w
            end = Jn@vn
            work = impulse@mid
            values = (1e3*np.linalg.norm(mid[:2]),1e3*np.linalg.norm(end[:2]),
                      1e3*abs(mid[2]),1e3*abs(end[2]),abs(work),abs(work-w@(J.T@impulse)))
            for name,value in zip(peaks,values,strict=True):
                peaks[name] = max(peaks[name],float(value))
            samples += 1
    cross = validate_interval(problem,replace(result,configuration_update=target),contacts)
    return dict(scheme=result.configuration_update,method=result.objective_mode,
                motion_cost=result.objective,duration_s=float(result.dt.sum()),
                independent=check,sticking_robot_point_cells=samples,peaks=peaks,
                passes_scc=cross['passed'],scc={k:v for k,v in cross['residuals'].items()
                                               if k.startswith('scc_')})


class TimedAttempt(dict):
    """Snapshot the actual seed before arming the isolated process CPU timer."""
    def __init__(self, path, cap, **fields):
        super().__init__(**fields)
        self.path, self.cap = path, cap

    def update(self, **fields):
        super().update(**fields)
        if self.cap and 'initial_sha256' in fields:
            signal.signal(signal.SIGPROF,signal.SIG_DFL)
            write_json(self.path,self)
            signal.setitimer(signal.ITIMER_PROF,self.cap)
        if self.cap and 'solver_cpu_s' in fields:
            signal.setitimer(signal.ITIMER_PROF,0.)

    def check_budget(self):
        # Kernel timer delivery can lag the process CPU clock in a VM.
        # Never accept a late return merely because SIGPROF was delayed.
        if self.cap and self['solver_cpu_s'] > self.cap:
            raise RuntimeError('Solver returned after the process CPU limit')


def compare(problem, keys, idx, args):
    update = args.scheme
    folder = ARCHIVE/{1:'sylvester',2:'syl-refresh',3:'before',4:'before'}[idx]
    path = folder/f'interval{idx}.npz'
    left,right = keys[idx:idx+2]
    identity = sha256(np.stack([left.q,right.q]).astype('<f8').tobytes()).hexdigest()
    seed = load_interval(path,identity)
    contacts = interval_contacts(problem,idx,left,len(seed.dt))
    row = TimedAttempt(args.output/f'comparison{idx}.json',getattr(args,'hard_cpu_s',None),
               index=idx,steps=len(seed.dt),endpoints_sha256=identity,
               seed_sha256=sha256(path.read_bytes()).hexdigest(),
               before=inspect_plan(problem,seed,contacts,update))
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
        if args.backend != 'ipopt':
            opts = {}
        settings = replace(settings,interval_backend=args.backend,
                           interval_derivatives=args.derivatives,max_iterations=65 if exact else 120,
                           options={**settings.options,**opts})
        row['solver'] = dict(backend=args.backend,derivatives=args.derivatives,max_iterations=settings.max_iterations,
                             tolerance=settings.tolerance, acceptance=settings.acceptance_tolerance,
                             hessian=opts.get('ipopt.hessian_approximation','exact'),
                             max_num_dir=ca.GlobalOptions.getMaxNumDir())
        start = perf_counter()
        try:
            result,_,_ = solve_interval(problem,idx,left,right,settings,steps=len(seed.dt),
                initial_guess=seed,configuration_update=update,matched_integration=True,
                timings=row,objective_mode=args.mode)
            row.check_budget()
        except RuntimeError as exc:
            row.update(accepted=False, rejection=str(exc), solve_wall_s=perf_counter()-start)
            return row
        row['solve_wall_s'] = perf_counter()-start
        save_interval(target,result,identity)
    result = load_interval(target,identity)
    if (result.continuation.get('interval_backend')!=args.backend
            or result.continuation.get('interval_derivatives','global')!=args.derivatives
            or result.configuration_update!=update or result.objective_mode!=args.mode
            or len(result.dt)!=len(seed.dt)
            or max(np.max(abs(result.q[i]-key.q)) for i,key in ((0,left),(-1,right)))>2.e-5):
        raise ValueError('Unexpected configuration, horizon or boundaries')
    if 'riccati' in result.continuation:
        row['riccati'] = result.continuation['riccati']
        row['kkt_recovery_steps'] = result.continuation['kkt_recovery_steps']
    row['iterations'] = result.continuation.get('motion_iterations')
    row['structure'] = result.continuation.get('structure')
    row['after'] = inspect_plan(problem,result,contacts,update)
    if not row['after']['independent']['passed']:
        raise ValueError('Independent SCC validation failed')
    row['accepted'] = True
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--indices',type=int,nargs='+',choices=[1,2,3,4],default=[1,2])
    ap.add_argument('--mode',choices=['feasibility','motion_cost'],default='feasibility')
    ap.add_argument('--derivatives',choices=INTERVAL_DERIVATIVES,default='global')
    ap.add_argument('--backend',choices=[*STAGEWISE_BACKENDS, 'fatrop-ocp'],
                    default='ipopt',help='One solver per process. Rejected solves never fall back.')
    ap.add_argument('--scheme',choices=[SCHEME,'contact_pmi_scc_centered'],default=SCHEME)
    ap.add_argument('--max-num-dir',type=int,choices=(4,8,16,24,32,64),
                    help='CasADi AD batch cap for this CLI process only')
    ap.add_argument('--hard-cpu-s',type=float,
                    help='POSIX CPU ceiling per isolated solver, including derivative setup')
    ap.add_argument('--verify',action='store_true',help='Re-audit serialized states only')
    args = ap.parse_args()
    if args.derivatives!='global' and (args.mode!='motion_cost' or args.backend not in STAGEWISE_BACKENDS):
        ap.error('Stagewise derivatives require IPOPT, CI-DDP or sparse KKT with --mode motion_cost')
    if args.derivatives=='implicit-sx' and args.scheme!='contact_pmi_scc_centered':
        ap.error('implicit-sx requires the centered PMI scheme')
    if args.backend!='ipopt' and args.mode!='motion_cost':
        ap.error('Use --mode motion_cost for the structured solvers')
    if args.hard_cpu_s is not None:
        if (args.verify or not hasattr(signal,'ITIMER_PROF') or not np.isfinite(args.hard_cpu_s)
                or args.hard_cpu_s<=0 or len(set(args.indices))!=len(args.indices)):
            ap.error('Use a positive POSIX solver budget with unique indices and a fresh solve')
        return isolated(args)
    configured_run(args)


def configured_run(args, *, model_directory=None):
    original = ca.GlobalOptions.getMaxNumDir()
    try:
        if args.max_num_dir is not None:
            ca.GlobalOptions.setMaxNumDir(args.max_num_dir)
        run(args,model_directory=model_directory)
    finally:
        ca.GlobalOptions.setMaxNumDir(original)


def isolated(args):
    from argparse import Namespace
    args.output.mkdir(parents=True,exist_ok=False)
    rejected = []
    for index in args.indices:
        child = Namespace(**{**vars(args),'indices':[index]})
        # The supervisor owns the scratch directory even if a native plugin
        # exhausts its CPU budget without ever returning control to Python.
        with TemporaryDirectory() as tmp:
            process = multiprocessing.get_context('spawn').Process(
                target=configured_run,args=(child,),kwargs={'model_directory':tmp})
            process.start()
            process.join()
        path = args.output/f'comparison{index}.json'
        if not path.exists():
            raise RuntimeError(f'Worker exited before producing solver inputs ({process.exitcode})')
        row = json.loads(path.read_text())
        if process.exitcode == -signal.SIGPROF:
            row.update(accepted=False,rejection='Process CPU limit',cpu_lower_bound_s=args.hard_cpu_s)
        elif (process.exitcode not in (0,1) or 'accepted' not in row
              or row['accepted']!=(process.exitcode==0)):
            raise RuntimeError(f'Unexpected solver worker exit {process.exitcode}')
        row['solver']['hard_cpu_s'] = args.hard_cpu_s
        write_json(path,row)
        if not row['accepted']:
            rejected.append(index)
    if rejected:
        raise SystemExit(f'No validated solution for intervals {rejected}')


def run(args, *, model_directory=None):
    if not args.verify and model_directory is None:
        args.output.mkdir(parents=True,exist_ok=False)
    rejected = []
    with (nullcontext(model_directory) if model_directory else TemporaryDirectory()) as tmp:
        p,keys,*_ = load_recorded_plan(ROOT,'panel',model_directory=Path(tmp)/'models')
        for idx in args.indices:
            row = compare(p,keys,idx,args)
            if not args.verify:
                write_json(args.output/f'comparison{idx}.json',row)
            if not row['accepted']:
                rejected.append(idx)
                print(idx,args.backend,'rejected',row['rejection'],flush=True)
                continue
            for stage in ['before','after']:
                r = row[stage]
                print(idx,stage,'SCC',r['passes_scc'],r['peaks'],r['scc'],flush=True)
    if rejected:
        raise SystemExit(f'No validated solution for intervals {rejected}')


if __name__=='__main__':
    main()
