"""Change one moving interval and execute the entire resulting plan in MuJoCo."""
import argparse
import hashlib
from pathlib import Path
from time import perf_counter, process_time

import numpy as np

from export_full_recording import load_recorded_plan
from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import FullEpisode, run_full_episode
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.optimization import TIMING_SEEDS
from contact_transfer.full_recording import save_interval, write_json
from contact_transfer.full_trajectory import solve_interval


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path('docs/validation/research_2026-11-24/plans'))
    parser.add_argument('--task', choices=('panel','assembly','box'), default='panel')
    parser.add_argument('--index',type=int,default=1)
    parser.add_argument('--seed',choices=TIMING_SEEDS,default='fddp')
    parser.add_argument('--method',choices=('ipopt','ci-ddp','ci-mpc'),default='ipopt')
    parser.add_argument('--feedback-filter',action='store_true',
                        help='Keep the barrier scale and allow feasibility steps at measured restarts')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--batch-readout',action='store_true',
                        help='Batch DDP residual and trajectory evaluation after the final solve')
    args = parser.parse_args()
    if args.batch_readout and args.method=='ipopt':
        parser.error('--batch-readout requires a DDP-based method')
    if args.feedback_filter and args.method!='ci-mpc':
        parser.error('--feedback-filter requires --method ci-mpc')
    out = args.output
    out.mkdir(parents=True,exist_ok=False)
    p, keys, intervals, contacts, _ = load_recorded_plan(
        args.root,args.task,model_directory=out/'models')
    k = args.index
    if not 0 <= k < len(intervals) or np.allclose(keys[k].q,keys[k+1].q):
        raise ValueError('Select a moving interval')
    before = intervals[k]
    solver = None
    if args.method != 'ipopt':
        from contact_transfer.implicit_ddp import ImplicitDDP
        solver = ImplicitDDP(verbose=True,feedback_filter=args.feedback_filter,
                             batch_readout=args.batch_readout)
    start, cpu = perf_counter(), process_time()
    try:
        result, new_contacts, check = solve_interval(
            p,k,keys[k],keys[k+1],scenario_solver_settings(),steps=len(before.dt),
            seed_method=args.seed,interval_solver=solver)
    except Exception as exc:
        write_json(out/'failure.json', dict(task=args.task,method=args.method,new_interval=k,
                   seconds=perf_counter()-start,cpu_seconds=process_time()-cpu,
                   reason=str(exc),last=solver.history[-1:] if solver else []))
        raise
    elapsed, cpu_seconds = perf_counter()-start, process_time()-cpu
    if not check['passed'] or result.continuation.get('initial_seed') != args.seed:
        raise RuntimeError('Expected a fresh, validated CITO solve')
    if (max(np.max(abs(result.q[j]-keys[k+n].q)) for n,j in enumerate((0,-1)))>2e-5):
        raise RuntimeError('Interval endpoint rejected')
    trajectories, candidates = list(intervals), list(contacts)
    trajectories[k], candidates[k] = result, new_contacts
    # The archived reference cannot describe the modified interval.
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    episode = FullEpisode(p,keys,tuple(trajectories),tuple(candidates))
    save_interval(out/'new-interval.npz',result,episode.identity()[1])
    comparison = dict(task=args.task,archive=str(args.root),new_interval=k,
                      other_intervals_and_keys='archived and revalidated',seed=args.seed,
                      seconds=elapsed,cpu_seconds=cpu_seconds,method=args.method,
                      feedback_filter=args.feedback_filter,batch_readout=args.batch_readout,
                      steps=len(result.dt),duration=float(sum(result.dt)),
                      archive_objective=before.objective,objective=result.objective,
                      independent=check,primal_residual=result.primal_residual,
                      interval_sha256=hashlib.sha256((out/'new-interval.npz').read_bytes()).hexdigest(),
                      continuation=result.continuation)
    write_json(out/'optimization.json',comparison)
    feedback = None
    if solver is not None:
        write_json(out/'iterations.json',solver.history)
    if args.method=='ci-mpc':
        from contact_transfer.implicit_mpc import ShrinkingHorizon
        feedback = ShrinkingHorizon(solver,k,out)
    trace,controller,scene,geometry = run_full_episode(
        episode,out/'native',feedback=feedback,progress=lambda t,d:print(f'{t:.1f}/{d:.1f}s',flush=True)
        if round(t*1000)%1000==0 else None)
    if feedback is not None:
        if not feedback.summary()['all_applied']:
            raise RuntimeError('Missed MPC update')
        episode = controller.episode
    report = assess(episode,trace,controller,scene,geometry=geometry)
    report['passive_objects'] = {key: trace.metadata[key] for key in (
        'object_equality_constraints_used','internal_gripper_equalities','object_actuators',
        'free_object_roots','object_pose_prescribed','attachments','external_disturbances')}
    write_json(out/'result.json',report)
    if not report['execution_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
