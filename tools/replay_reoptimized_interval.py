"""Change one moving interval and execute the entire resulting plan in MuJoCo."""
import argparse
import hashlib
from pathlib import Path
from time import perf_counter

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
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True,exist_ok=False)
    p, keys, intervals, contacts, _ = load_recorded_plan(
        args.root,args.task,model_directory=out/'models')
    k = args.index
    if not 0 <= k < len(intervals) or np.allclose(keys[k].q,keys[k+1].q):
        raise ValueError('Select a moving interval')
    before = intervals[k]
    start = perf_counter()
    result, new_contacts, check = solve_interval(
        p,k,keys[k],keys[k+1],scenario_solver_settings(),steps=len(before.dt),seed_method=args.seed)
    elapsed = perf_counter()-start
    if not check['passed'] or result.continuation.get('initial_seed') != args.seed:
        raise RuntimeError('Expected a fresh, validated CITO solve')
    trajectories, candidates = list(intervals), list(contacts)
    trajectories[k], candidates[k] = result, new_contacts
    # The archived reference cannot describe the modified interval.
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    episode = FullEpisode(p,keys,tuple(trajectories),tuple(candidates))
    save_interval(out/'new-interval.npz',result,episode.identity()[1])
    comparison = dict(task=args.task,archive=str(args.root),new_interval=k,
                      other_intervals_and_keys='archived and revalidated',seed=args.seed,
                      seconds=elapsed,archive_objective=before.objective,objective=result.objective,
                      independent=check,primal_residual=result.primal_residual,
                      interval_sha256=hashlib.sha256((out/'new-interval.npz').read_bytes()).hexdigest(),
                      continuation=result.continuation)
    write_json(out/'optimization.json',comparison)
    trace,controller,scene,geometry = run_full_episode(
        episode,out/'native',progress=lambda t,d:print(f'{t:.1f}/{d:.1f}s',flush=True)
        if round(t*1000)%1000==0 else None)
    report = assess(episode,trace,controller,scene,geometry=geometry)
    report['passive_objects'] = {key: trace.metadata[key] for key in (
        'object_equality_constraints_used','internal_gripper_equalities','object_actuators',
        'free_object_roots','object_pose_prescribed','attachments','external_disturbances')}
    write_json(out/'result.json',report)
    if not report['execution_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
