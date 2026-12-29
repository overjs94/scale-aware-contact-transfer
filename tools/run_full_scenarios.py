#!/usr/bin/env python3
"""Run genuine complete-task P/G selection, native execution and ablations."""
import argparse
from dataclasses import replace
from pathlib import Path
from contact_transfer.full_pipeline import ABLATIONS,run_task,scenario_solver_settings,source_solver_settings
from contact_transfer.optimization import (NLP_BACKENDS, TIMING_SEEDS, TARGET_PROFILES,
                                           INTERVAL_BACKENDS, INTERVAL_POLICIES)
from contact_transfer.sequence import SEARCH_METHODS
from contact_transfer.optimization import simple_bound_options
from contact_transfer.conic_backends import CONIC_BACKENDS,ConicSettings


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workcell',type=Path,help='Robot, tool, mount and servo configuration')
    parser.add_argument('--tasks',nargs='+',choices=['panel','box','assembly'],default=['panel','box','assembly'])
    parser.add_argument('--variants',nargs='+',choices=ABLATIONS,default=list(ABLATIONS))
    parser.add_argument('--steps',type=int,default=16)
    parser.add_argument('--max-steps',type=int,default=64)
    parser.add_argument('--iterations',type=int,default=1000)
    parser.add_argument('--solver-cpu-seconds',type=float,default=180.,help='Identical per-NLP CPU budget for every method and adaptive grid attempt')
    parser.add_argument('--output',type=Path,default=Path('outputs/full_scenarios'))
    parser.add_argument('--web',type=Path)
    parser.add_argument('--keyframe-archive',type=Path,help='Explicitly revalidate earlier optimized target keyframes against current mechanics, task and source prior')
    parser.add_argument('--interval-archive',type=Path,help='Explicitly revalidate earlier sticking-only intervals with unchanged physical constraints')
    parser.add_argument('--verbose',action='store_true')
    parser.add_argument('--solver',choices=NLP_BACKENDS,default='ipopt')
    parser.add_argument('--source-solver',choices=NLP_BACKENDS,help='Defaults to --solver')
    parser.add_argument('--source-bounds',action='store_true',
                        help='Extract single-variable bounds for source IPOPT only')
    parser.add_argument('--source-expand',action=argparse.BooleanOptionalAction,
                        help='Expand only the source graph to SX (default on for IPOPT)')
    parser.add_argument('--interval-seed',choices=TIMING_SEEDS,default='smooth')
    parser.add_argument('--interval-backend', choices=INTERVAL_BACKENDS, default='inherit',
                        help='Select Sec. IV independently of keyframes and initialization')
    parser.add_argument('--interval-policy', choices=INTERVAL_POLICIES, default='auto',
                        help='compact groups equivalent dwell cells, transcribe uses the full moving formulation')
    parser.add_argument('--target-profile',choices=TARGET_PROFILES,default='base',
                        help='Optional IPOPT profile for III-C only')
    parser.add_argument('--selection-search',choices=SEARCH_METHODS,default='bounded')
    parser.add_argument('--conic-solver',choices=CONIC_BACKENDS,default='clarabel')
    parser.add_argument('--configuration',type=Path,help='Validated JSON task-policy overrides; resolved values recorded with every run')
    args=parser.parse_args();settings=scenario_solver_settings(args.iterations,args.verbose,args.solver_cpu_seconds,args.solver);passed=True
    settings = replace(settings, interval_seed=args.interval_seed, target_profile=args.target_profile,
                       interval_backend=args.interval_backend,interval_policy=args.interval_policy)
    source = source_solver_settings(backend=args.source_solver or args.solver,
                                    expand=args.source_expand)
    if args.source_bounds:
        if source.backend != 'ipopt':
            parser.error('--source-bounds requires source IPOPT')
        source.options.update(simple_bound_options())
    for task in args.tasks:
        result=run_task(task,args.output/task,variants=args.variants,selection_search=args.selection_search,steps=args.steps,max_steps=args.max_steps,settings=settings,web_directory=args.web,keyframe_archive=args.keyframe_archive,interval_archive=args.interval_archive,configuration=args.configuration,workcell=args.workcell,source_settings=source,conic_settings=ConicSettings(backend=args.conic_solver));passed=passed and all(r['execution_passed'] for v,r in result.items() if v=='full');print(task,{v:r['execution_passed'] for v,r in result.items()},flush=True)
    return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
