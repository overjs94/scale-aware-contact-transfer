"""Matched full-sequence benchmark. Recorded motions can be used as initial guesses only."""
from dataclasses import replace
from pathlib import Path
import argparse
import hashlib
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from tempfile import TemporaryDirectory
import time

import numpy as np

from contact_transfer.full_recording import save_interval, write_json
from contact_transfer.trajectory import interval_structure
from contact_transfer.full_validation import validate_interval
from contact_transfer.strict_pmi import strict_settings, strict_status, small_barrier
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_trajectory import solve_interval
from contact_transfer.optimization import INTERVAL_BACKENDS, INTERVAL_DERIVATIVES, INTERVAL_POLICIES
from contact_transfer.discretization import SCHEMES
from contact_transfer.equation_contract import literal_integration
from export_full_recording import load_recorded_plan


DEFAULT_ROOT = Path('docs/validation/short-tip/plans')


def motion_profile(args, settings, limit, row):
    """Use the panel settings, with explicit, recorded recovery options."""
    work_form = getattr(args, 'work_form', 'direct')
    scale = getattr(args, 'integration_scale', 1.)
    if work_form != 'direct':
        row['work_form'] = work_form
    if scale != 1.:
        row['integration_scale'] = scale
    options = {**settings.options, 'ipopt.mu_strategy':'monotone', 'ipopt.mu_init':1.e-6}
    tight = getattr(args, 'tight_work', False)
    if tight:
        row.update(tight_work=True)
    analytic = getattr(args, 'analytic_work', False)
    if analytic:
        row.update(analytic_work=True)
    if getattr(args, 'small_barrier', False):
        row.update(small_barrier=True)
        options = small_barrier(options)
    if getattr(args, 'acceptable', False):
        # CI-DDP also reads the acceptable dual / cost / count options.
        # Both backends still have to pass all primal and physical checks.
        row['acceptable_dual'] = 1.e-3
        options.update({
            'ipopt.acceptable_tol':1.e-3, 'ipopt.acceptable_dual_inf_tol':1.e-3,
            'ipopt.acceptable_compl_inf_tol':1.e-5,
            'ipopt.acceptable_constr_viol_tol':settings.tolerance,
            'ipopt.acceptable_obj_change_tol':1.e-5, 'ipopt.acceptable_iter':1})
    predictor = getattr(args, 'ipopt_predictor_iterations', 0)
    if predictor and (not args.strict or args.backend not in ('ipopt', 'ci-ddp-merit') or args.small_barrier
                      or args.seed_directory is not None or not 0 < predictor < limit):
        raise ValueError('Staged IPOPT needs strict independent initialization and remaining iterations')
    return replace(settings, pmi_tight_work=tight, pmi_analytic_work=analytic,
                   ipopt_predictor_iterations=predictor,
                   pmi_work_form=work_form, pmi_integration_scale=scale,
                   max_iterations=limit, verbose=getattr(args, 'verbose', False),
                   options=options)


def solve_intervals(args, *, recorded=None, restoration_reference=None):
    """Yield after each interval so paired runs can alternate solver order."""
    out = args.output
    if restoration_reference is not None and (not args.strict or not args.matched_pmi or
            args.seed_directory or args.ipopt_predictor_iterations or len(args.indices or ()) != 1):
        raise ValueError('Restore one strict PMI motion from the common reference')
    out.mkdir(parents=True,exist_ok=False)
    if recorded is None:
        recorded = load_recorded_plan(args.root, args.task, model_directory=out/'models')
    p, keys, old, previous_contacts, _ = recorded
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    settings = replace(scenario_solver_settings(solver_cpu_seconds=args.budget),
                       interval_backend=args.backend, interval_policy=args.policy,
                       interval_derivatives=getattr(args,'derivatives','global'))
    strict = getattr(args, 'strict', False)
    if strict:
        if not args.matched_pmi or getattr(args, 'acceptable', False):
            raise ValueError('Strict PMI requires --matched-pmi without --acceptable')
        settings = strict_settings(settings)
    summary = dict(task=args.task, backend=args.backend, policy=args.policy,
                   input_report_sha256=hashlib.sha256((args.root/args.task/'full/result.json').read_bytes()).hexdigest(),
                   derivatives=settings.interval_derivatives,seed=settings.interval_seed, keyframes=len(keys), budget=args.budget,
                   intervals=[], planned=False)
    if strict:
        summary['strict'] = True
    update=getattr(args,'update',None)
    if update is not None:
        summary.update(configuration_update=update,fixed_sites=True)
    matched_pmi = getattr(args, 'matched_pmi', False)
    limit = getattr(args, 'motion_iterations', 65)
    if matched_pmi:
        import casadi as ca
        if (update != 'contact_pmi_scc_centered' or args.policy not in ('auto','compact') or
                settings.interval_derivatives != 'implicit-sx' or args.backend not in ('ci-ddp-merit','ipopt')):
            raise ValueError('Matched PMI requires auto or compact, centered PMI, implicit-sx and CI-DDP merit or IPOPT')
        summary.update(seed='archived_motion', max_num_dir=ca.GlobalOptions.getMaxNumDir(),
                       tolerance=settings.tolerance, acceptance=settings.acceptance_tolerance,
                       independent_tolerance=2.e-5,
                       max_motion_iterations=limit)
    indices=list(range(len(keys)-1))
    if args.indices is not None:
        if not args.indices or not set(args.indices).issubset(indices):
            raise ValueError('Invalid interval indices')
        indices=sorted(set(args.indices))
    if matched_pmi:
        # Run unresolved transitions first. All intervals have independent seeds.
        indices.sort(key=lambda k: (old[k].objective_mode != 'motion_cost',
                                    -len(interval_structure(previous_contacts[k],len(old[k].dt))['unresolved_cells'])))
    for k in indices:
        left,right=keys[k:k+2]
        row = dict(index=k, start=left.phase, end=right.phase, steps=len(old[k].dt),
                   endpoints_sha256=hashlib.sha256(np.stack([left.q,right.q]).astype('<f8').tobytes()).hexdigest(),
                   passed=False)
        print('Start', k, left.phase, right.phase, flush=True)
        seed = None
        profile = settings
        if matched_pmi:
            if old[k].objective_mode == 'motion_cost':
                seed = old[k]
                if getattr(args, 'seed_directory', None) is not None:
                    from contact_transfer.full_recording import load_interval
                    path = args.seed_directory/f'interval{k}.npz'
                    seed = load_interval(path, row['endpoints_sha256'])
                    if len(seed.dt) != row['steps'] or seed.objective_mode != old[k].objective_mode:
                        raise ValueError('Incompatible archived seed')
                    row['seed_file_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
                profile = motion_profile(args, settings, limit, row)
                if restoration_reference is not None:
                    barrier = getattr(args, 'restoration_profile', 'default')
                    if barrier != 'default':
                        row['restoration_profile'] = barrier
                        profile = replace(profile, pmi_restoration_profile=barrier)
            elif old[k].objective_mode not in ('fixed_mode_dwell','fixed_mode_retreat'):
                raise ValueError('Unsupported archived interval mode')
            row.update(seed='explicit' if seed is not None else 'smooth',
                       max_iterations=profile.max_iterations)
        wall,cpu = time.perf_counter(),time.process_time()
        try:
            result,contacts,check = solve_interval(p,k,left,right,profile,steps=row['steps'],timings=row,initial_guess=seed,
                configuration_update=update,matched_integration=update is not None,restoration_reference=restoration_reference)
            row.update(total_cpu_s=time.process_time()-cpu,total_wall_s=time.perf_counter()-wall)
            if matched_pmi:
                check = validate_interval(p,result,contacts,audit_work=True)
                if (result.continuation['initial_seed'] != row['seed'] or
                        result.continuation['interval_backend'] != args.backend or
                        result.objective_mode != old[k].objective_mode or
                        'initial_sha256' not in row):
                    raise ValueError('Mismatched initial state, backend or mode')
                if strict:
                    strict_status(summary, row)
                    if not 0 <= result.primal_residual <= summary['tolerance']:
                        raise ValueError('Strict primal bound exceeded')
                row.update(iterations=result.continuation['motion_iterations'],
                           derivative_mode=result.continuation['interval_derivatives'])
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
        summary['intervals'].sort(key=lambda item: item['index'])
        write_json(out/'planning.json',summary)
        yield row
    rows=summary['intervals']
    summary.update(planned=len(rows)==len(keys)-1 and all(r['passed'] for r in rows),total_cpu_s=sum(r['total_cpu_s'] for r in rows),
                   total_wall_s=sum(r['total_wall_s'] for r in rows))
    if summary['planned']:
        summary['objective']=sum(r['objective'] for r in rows)
    write_json(out/'planning.json',summary)
    yield summary


def _independent_chunk(args):
    """Each process owns a separate model directory and solver state."""
    return list(solve_intervals(args))[-1]


def _merge_chunks(out,reports,folders,indices):
    first=reports[0]
    by_index={}
    for report,folder in zip(reports,folders,strict=True):
        if any(report.get(k)!=first.get(k) for k in
               ('task','backend','input_report_sha256','keyframes','policy','seed','budget',
                'configuration_update','fixed_sites','derivatives')):
            raise ValueError('Different interval worker inputs')
        for row in report['intervals']:
            k=row['index']
            archive=folder/f'interval{k}.npz'
            if k in by_index or archive.exists()!=row['passed']:
                raise ValueError('Duplicate or inconsistent interval output')
            by_index[k]=(row,archive)
    if sorted(by_index)!=sorted(indices):
        raise ValueError('Incomplete worker index coverage')
    rows=[]
    for k in sorted(indices):
        row,archive=by_index[k]
        rows.append(row)
        if row['passed']:
            archive.rename(out/archive.name)
    planned=(len(rows)==first['keyframes']-1 and all(row['passed'] for row in rows))
    result=dict(first,intervals=rows,planned=planned)
    for field in ('total_wall_s','total_cpu_s'):
        result[field]=sum(row[field] for row in rows)
    if planned:
        result['objective']=sum(row['objective'] for row in rows)
    return result


def solve_sequence(args):
    # Certified endpoints include zero endpoint velocities. The independent
    # intervals carry no state or multipliers from their neighbours.
    started=time.perf_counter()
    workers=getattr(args,'workers',1)
    if workers<1:
        raise ValueError('Positive worker count required')
    if workers==1:
        result=_independent_chunk(args)
    else:
        out=args.output
        out.mkdir(parents=True,exist_ok=False)
        with TemporaryDirectory(dir=out) as temp:
            if args.indices is None:
                # Get the same endpoints as the serial loader. Do not infer
                # horizon length from the presence of old trajectory files.
                _,keys,*_=load_recorded_plan(args.root,args.task,model_directory=Path(temp)/'setup')
                indices=list(range(len(keys)-1))
            else:
                indices=sorted(args.indices)
            if not indices or len(indices)!=len(set(indices)):
                raise ValueError('Unique interval indices required')
            workers=min(workers,len(indices))
            folders=[Path(temp)/f'worker{i}' for i in range(workers)]
            jobs=[argparse.Namespace(**{**vars(args),'workers':1,'output':folder,
                                       'indices':indices[i::workers]}) for i,folder in enumerate(folders)]
            with ProcessPoolExecutor(workers,mp_context=multiprocessing.get_context('spawn')) as pool:
                reports=list(pool.map(_independent_chunk,jobs))
            result=_merge_chunks(out,reports,folders,indices)
    result.update(workers=workers,sequence_wall_s=time.perf_counter()-started)
    write_json(args.output/'planning.json',result)
    return result


def paired_sequence(args):
    if args.indices is not None:
        raise ValueError('The paired protocol requires a complete sequence')
    methods=('ipopt','ci-ddp-merit' if getattr(args,'matched_pmi',False) else 'ci-ddp')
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
            if field not in a or field not in b or a[field]!=b[field]:
                raise ValueError(f'Unmatched {field} at {k}')
        k+=1


def parse_args(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--work-form',choices=('direct','bounded','bounded-projection'),default='direct')
    parser.add_argument('--integration-scale',type=float,default=1.)
    parser.add_argument('--tight-work', action='store_true', help='Tighten final SCC work and speed smoothing')
    parser.add_argument('--analytic-work', action='store_true', help='Evaluate free-body gravity work without energy subtraction')
    parser.add_argument('--ipopt-predictor-iterations', type=int, default=0,
                        help='Initial IPOPT steps with a sparse approximate Hessian before exact refinement')
    parser.add_argument('--small-barrier', action='store_true', help='Small IPOPT initial barrier and bound pushes, no bound relaxation')
    parser.add_argument('--seed-directory', type=Path, help='Alternative interval NPZs for motion initialization only')
    parser.add_argument('--strict', action='store_true', help='Disable acceptable exits and check unrelaxed termination on every interval')
    parser.add_argument('--acceptable',action='store_true', help='Diagnostic only: allow 1e-3 dual error while preserving primal gates')
    parser.add_argument('--motion-iterations', type=int, default=65)
    parser.add_argument('--verbose', action='store_true')
    parser.add_argument('--matched-pmi', action='store_true',
                        help='Use matched panel PMI settings and archived motion seeds')
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--task',choices=('panel','box','assembly'),required=True)
    parser.add_argument('--update',choices=SCHEMES,
                        help='Matched integration study with fixed contact sites and common smooth seeds')
    parser.add_argument('--backend',choices=[m for m in (*INTERVAL_BACKENDS,'pair') if m!='inherit'],required=True)
    parser.add_argument('--derivatives',choices=INTERVAL_DERIVATIVES,default='global')
    parser.add_argument('--policy',choices=INTERVAL_POLICIES,default='transcribe')
    parser.add_argument('--budget',type=float,default=600.)
    parser.add_argument('--workers',type=int,default=1,
                        help='Parallel independent keyframe intervals, use one BLAS thread per worker')
    parser.add_argument('--indices',type=int,nargs='+',help='Fresh independent repeats, never a full trial by themselves')
    args=parser.parse_args(argv)
    if args.backend == 'pair' and args.workers != 1:
        parser.error('Alternating two solvers requires one worker')
    if args.strict and (args.acceptable or not args.matched_pmi):
        parser.error('--strict requires --matched-pmi without --acceptable')
    if not args.matched_pmi and (args.work_form != 'direct' or args.acceptable or args.tight_work or
            args.small_barrier or args.seed_directory or args.analytic_work or args.ipopt_predictor_iterations or
            args.integration_scale != 1. or
            args.motion_iterations != 65 or args.verbose):
        parser.error('These PMI solver controls require --matched-pmi')
    if args.matched_pmi:
        import casadi as ca
        if args.workers != 1:
            parser.error('Matched PMI uses one worker per process')
        ca.GlobalOptions.setMaxNumDir(16)
    return args


if __name__=='__main__':
    args = parse_args()
    if args.backend=='pair':
        raise SystemExit(0 if paired_sequence(args) else 1)
    trial=solve_sequence(args)
    raise SystemExit(0 if all(row['passed'] for row in trial['intervals']) else 1)
