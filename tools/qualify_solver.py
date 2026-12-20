"""Run one isolated solver/stage on the archived full task, without a plan cache."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter, process_time

import numpy as np

from contact_transfer.full_pipeline import FullPlanner, scenario_solver_settings, source_solver_settings
from contact_transfer.optimization import TIMING_SEEDS, simple_bound_options
from contact_transfer.full_recording import load_key
from contact_transfer.full_scenario import FullTask, FullProblem, polish_keyframe
from contact_transfer.full_scene import build_scene
from contact_transfer.full_validation import Geometry, validate_keyframe
from contact_transfer.full_trajectory import solve_interval
from export_full_recording import original_identity
from contact_transfer.spherical_tool import archived_tool


def prepare(args, work):
    folder = args.root / args.task / 'full'
    choice = json.loads((folder/'result.json').read_text())['selection']
    types, assignment = choice['selected_types'], choice['selected_assignment']
    archive = folder/'planning'/(''.join(types)+'_'+''.join(map(str,assignment)))
    manifest = json.loads((archive/'planning-manifest.json').read_text())
    task = FullTask.load(args.task, work/'task', configuration=manifest['configuration'])
    backend = args.backend if args.stage == 'source' else 'ipopt'
    # Freeze the benchmark baseline, even when the production default changes.
    source = source_solver_settings(backend=backend, expand=False)
    settings = scenario_solver_settings(backend=args.backend, solver_cpu_seconds=args.cpu)
    setting = source if args.stage == 'source' else settings
    if getattr(args, 'bounds', False):
        if args.backend != 'ipopt':
            raise ValueError('Bound extraction profile requires IPOPT')
        setting.options.update(simple_bound_options())
    if args.stage == 'source' and args.backend == 'ipopt':
        source.options['ipopt.max_cpu_time'] = args.cpu
    if args.stage == 'target' and args.backend == 'ipopt':
        from dataclasses import replace
        profile = {(False,False):'base', (True,False):'expand',
                   (False,True):'spral', (True,True):'expand-spral'}
        settings = replace(settings,target_profile=profile[args.expand,args.spral])
    else:
        if args.spral:
            setting.options['ipopt.linear_solver'] = 'spral'
        if args.expand:
            setting.options['expand'] = True
    p = FullProblem.create(task, work/'models', types, assignment, refine_source=True,
                           source_settings=source, archived_tool=archived_tool(manifest))
    steps = manifest['steps']
    if args.stage == 'source':
        def run():
            # Bypass the memoizing wrapper, including on repeated input.
            rec = p._compute_source(task.keyframes[args.index])['record']
            if not rec.get('source_certificate'):
                raise RuntimeError(str(rec.get('source_failure', rec.get('source_status'))))
            return dict(rho=rec.get('source_rho',rec.get('source_rho_after')), certificate=rec['source_certificate'],
                        verification=rec.get('source_independent_validation',rec.get('source_validation_residual')))
    else:
        geometry = Geometry(p, build_scene(p, work/'scene.xml'))
        planner = FullPlanner(task, work/'planner', steps=steps, settings=settings, source_settings=source)

        def endpoint(index):
            path = archive/f'key{index}.npz'
            key = load_key(path, original_identity(path))
            if not validate_keyframe(p,key,planner.environment(p,index))['passed']:
                raise ValueError('Archived endpoint rejected')
            return key

        if args.stage == 'target':
            previous = endpoint(args.index-1) if args.index else None
            env = planner.environment(p,args.index)
            p.source(task.keyframes[args.index])

            def run():
                key = p.keyframe(args.index, previous, environment=env, settings=settings)
                key = polish_keyframe(p,key,env)
                if not validate_keyframe(p,key,env)['passed'] or geometry.discover([key.q]):
                    raise ValueError('Keyframe mechanics or geometry rejected')
                return dict(rho=key.rho, objective=key.objective, residual=key.primal_residual)
        else:
            k = args.index
            left, right = endpoint(k), endpoint(k+1)
            if np.allclose(left.q,right.q):
                raise ValueError('Select a moving interval')
            def run():
                kwargs = {} if args.seed == 'smooth' else dict(seed_method=args.seed)
                result, contacts, check = solve_interval(
                    p,k,left,right,settings,steps=steps,**kwargs)
                if not check['passed'] or geometry.discover(result.q):
                    raise ValueError('Interval mechanics or geometry rejected')
                return dict(objective=result.objective, residual=result.primal_residual,
                            complementarity=result.complementarity_residual,
                            friction=result.friction_residual, gap=result.minimum_gap,
                            gripper_velocity=result.gripper_velocity_residual,
                            steps=steps, contacts=[c.name for c in contacts],
                            duration=float(sum(result.dt)), continuation=result.continuation)
    return run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',choices=('panel','box','assembly'),default='panel')
    parser.add_argument('--stage',choices=('source','target','cito'),default='cito')
    parser.add_argument('--root',type=Path,default=Path('docs/validation/short-tip/plans'))
    parser.add_argument('--backend',default='ipopt')
    parser.add_argument('--index',type=int)
    parser.add_argument('--seed',choices=TIMING_SEEDS,default='smooth')
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--cpu',type=float)
    parser.add_argument('--spral',action='store_true')
    parser.add_argument('--expand',action='store_true')
    parser.add_argument('--bounds',action='store_true')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.spral and args.backend != 'ipopt':
        parser.error('SPRAL is an IPOPT linear solver')
    if args.cpu is None:
        args.cpu = 180. if args.stage == 'source' else 150.
    if not np.isfinite(args.cpu) or args.cpu <= 0:
        parser.error('CPU budget must be positive')
    if args.index is None:
        args.index = 1 if args.stage == 'cito' else 0
    if args.repeats < 1 or args.index < 0 or (args.stage != 'cito' and args.seed != 'smooth'):
        parser.error('Invalid repetitions, stage or key index')
    results = []
    with TemporaryDirectory() as tmp:
        run = prepare(args,Path(tmp))
        for _ in range(args.repeats):
            start = perf_counter()
            cpu_start = process_time()
            try:
                result = dict(passed=True, **run())
            except (RuntimeError, ValueError) as exc:
                result = dict(passed=False,error=str(exc)[:450])
                if isinstance(exc.__cause__, RuntimeError):
                    result["backend_error"] = str(exc.__cause__).strip()[-650:]
            result['seconds'] = perf_counter()-start
            result["process_seconds"] = process_time()-cpu_start
            results.append(result)
            args.output.parent.mkdir(parents=True,exist_ok=True)
            args.output.write_text(json.dumps(dict(
                task=args.task,stage=args.stage,index=args.index,backend=args.backend,
                expand=args.expand,spral=args.spral,bounds=args.bounds,seed=args.seed,
                ipopt_cpu_limit_s=args.cpu if args.backend == "ipopt" else None,trials=results),
                indent=2,allow_nan=False,default=lambda x:x.item())+'\n')
            if not result['passed']:
                raise SystemExit(1)


if __name__ == '__main__':
    main()
