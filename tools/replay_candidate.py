"""Physically execute one accepted assignment from a complete discrete search."""
import argparse
from pathlib import Path
from contact_transfer.full_execution import FullEpisode, run_full_episode
from contact_transfer.full_assessment import assess
from contact_transfer.full_recording import write_json
from export_full_recording import load_recorded_plan


def replay(root, task, candidate, out):
    out.mkdir(exist_ok=False,parents=True)
    problem,keys,intervals,contacts,record = load_recorded_plan(
        root,task,model_directory=out/'models',accepted_candidate=candidate)
    # Recompute interpolation in the candidate's own scene, even for the winner.
    (problem.directory/'dense-reference.npz').unlink(missing_ok=True)
    episode = FullEpisode(problem,keys,intervals,contacts)
    trace,controller,scene,geometry = run_full_episode(
        episode,out/'native',progress=lambda t,d:print(f'{t:.1f}/{d:.1f}',flush=True))
    result = assess(episode,trace,controller,scene,geometry=geometry)
    if (episode.identity()!=(trace.metadata['case_id'],trace.metadata['plan_id'])
            or trace.metadata['attachments'] or trace.metadata['object_pose_prescribed']
            or trace.metadata['object_actuators'] or trace.metadata['object_equality_constraints_used']):
        raise ValueError('Invalid candidate trace')
    result.update(record)
    result['native'] = {k:trace.metadata[k] for k in ('case_id','plan_id','timestep',
                       'scene_sha256','compiled_model_sha256','engine_version','controller_configuration')}
    write_json(out/'result.json',result)
    print(candidate,result['execution_passed'],result['task_metrics'])
    return result['execution_passed']


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,required=True)
    cli.add_argument('--task',choices=['panel','box','assembly'],required=True)
    cli.add_argument('--candidate',required=True,help='Types and assignment such as PPP_012')
    cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args()
    raise SystemExit(0 if replay(args.root,args.task,args.candidate,args.output) else 1)
