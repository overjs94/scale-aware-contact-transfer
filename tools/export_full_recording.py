#!/usr/bin/env python3
"""Export a finished full-task trace without rerunning its physical experiment."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path
import numpy as np
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_scenario import FullTask,FullProblem
from contact_transfer.full_recording import load_key,load_interval
from contact_transfer.full_trajectory import interval_contacts,initial_interval
from contact_transfer.full_validation import validate_keyframe,validate_interval
from contact_transfer.full_scene import build_scene,support_contacts
from contact_transfer.paper_execution import CoupledEpisode
from contact_transfer.full_view import export_full
from contact_transfer.spherical_tool import archived_tool


def original_identity(path):
    with np.load(path,allow_pickle=False) as a:return json.loads(str(a['metadata_json']))['identity']


def load_recorded_plan(root,task_id,variant='full',*,model_directory=None,accepted_candidate=None):
    root=Path(root);folder=root/task_id/variant;report=json.loads((folder/'result.json').read_text());selection=report['selection'];config=folder/'resolved-task-configuration.json'
    if accepted_candidate is not None:
        if variant!='full' or model_directory is None or (folder/'plan-origin.json').exists():
            raise ValueError('A candidate replay requires a full search and a separate output directory')
        matches=[item for item in selection['accepted_candidates']
                 if ''.join(item['types'])+'_'+''.join(map(str,item['assignment']))==accepted_candidate]
        if len(matches)!=1:
            raise ValueError('Expected one accepted assignment in the search record')
        selected=matches[0]
        selection=dict(selection,selected_types=selected['types'],selected_assignment=selected['assignment'])
        report=dict(candidate=selected,selected_by_search=all(
            selection[k]==report['selection'][k] for k in ('selected_types','selected_assignment')))
    if not config.exists():config=root/task_id/'resolved-task-configuration.json'
    planning=folder/'planning' if (folder/'planning').exists() else root/task_id/'full/planning'
    candidate=planning/(''.join(selection['selected_types'])+'_'+''.join(map(str,selection['selected_assignment'])))
    if (folder/'plan-origin.json').exists():
        origin=json.loads((folder/'plan-origin.json').read_text());candidate=Path(origin['planning_directory'])
        if not candidate.exists() and origin.get('bundle_relative_planning_directory'):
            candidate=(folder/origin['bundle_relative_planning_directory']).resolve()
    from contact_transfer.optimization import SolverSettings
    from contact_transfer.conic_backends import ConicSettings
    manifest=candidate/'planning-manifest.json';numerics=json.loads(manifest.read_text()) if manifest.exists() else {}
    task=FullTask.load(task_id,root/task_id/'task' if model_directory is None else Path(model_directory).parent/'task',configuration=json.loads(config.read_text()) if config.exists() else numerics.get('configuration'))
    source_settings=SolverSettings(**numerics['source_settings']) if numerics.get('source_settings') else None
    conic_settings=ConicSettings(**numerics['conic_settings']) if numerics.get('conic_settings') else None
    p=FullProblem.create(task,candidate if model_directory is None else model_directory,selection['selected_types'],selection['selected_assignment'],refine_source=selection['source_refinement_enabled'],source_settings=source_settings,conic_settings=conic_settings,archived_tool=archived_tool(numerics));keys=[];rs=[];cs=[]
    # Replaying a different tool can preserve the entire joint vector. Check
    # exact prepared URDFs before interpreting any of the saved contact forces.
    if numerics.get('models'):
        for arm, model, spec, saved in zip(p.full_robots, numerics['models'][:len(p.full_robots)],
                                           p.specs, numerics['specs'], strict=True):
            if hashlib.sha256(arm.path.read_bytes()).hexdigest() != model['urdf_sha256']:
                raise ValueError("Recorded arm/tool geometry differs from the planning manifest")
            # Preserve historical metadata in the case ID, including its license label.
            if 'point_tool_profile' in spec:
                spec['point_tool_profile']['license'] = saved['point_tool_profile']['license']
    if model_directory is not None and (candidate/'dense-reference.npz').exists():
        shutil.copyfile(candidate/'dense-reference.npz',p.directory/'dense-reference.npz')
    for k,goal in enumerate(task.keyframes):
        path=candidate/f'key{k}.npz';key=load_key(path,original_identity(path));env=tuple(c for c in support_contacts(p,goal['phase'],1) if c.name in key.environment_reactions)
        if np.max(abs(key.q[p.system.object_q]-goal['object_q']))>2e-5 or not validate_keyframe(p,key,env)['passed']:raise RuntimeError(f'Current task/independent keyframe gate rejected {k}')
        keys.append(key)
    for k,(left,right) in enumerate(zip(keys[:-1],keys[1:])):
        path=candidate/f'interval{k}.npz';r=load_interval(path,original_identity(path));contacts=interval_contacts(p,k,left,len(r.dt))
        if accepted_candidate is not None:
            if (not np.allclose(r.q[[0,-1]],np.stack([left.q,right.q]),rtol=0,atol=2e-5)
                    or selected['transition_costs'][k]!=r.objective):
                raise ValueError('Candidate trajectory differs from the ranked solution')
        if not validate_interval(p,r,contacts)['passed']:raise RuntimeError(f'Current independent interval gate rejected {k}')
        if variant=='fixed_path':
            steps=len(r.dt);duration=float(r.dt.sum());contacts=interval_contacts(p,k,left,steps);r=initial_interval(p,k,left,right,steps,duration,contacts)
        rs.append(r);cs.append(contacts)
    if accepted_candidate is not None:
        if (selected['keyframe_costs']!=[k.objective for k in keys]
                or len(rs)!=len(selected['transition_costs'])):
            raise ValueError('Candidate keys differ from the ranked solution')
    return p,tuple(keys),tuple(rs),tuple(cs),report


def export_recording(root,task_id,variant,web,*,dataset_id=None,title=None):
    import re
    if dataset_id is not None and not re.fullmatch(r"[a-z0-9_]+",dataset_id):
        raise ValueError("Expected a simple recording ID")
    root=Path(root);folder=root/task_id/variant;p,keys,rs,cs,report=load_recorded_plan(root,task_id,variant)
    # Playback needs the accepted phase schedule, not a second dense IK solve.
    from contact_transfer.full_execution import FullEpisode
    episode=FullEpisode(p,tuple(keys),tuple(rs),tuple(cs));trace=ExecutionTrace.load(folder/'native/execution.npz');scene=build_scene(p,folder/'native/export-scene-check.xml',timestep=trace.metadata['timestep'],contacts_enabled=variant!='contact_disabled')
    if hashlib.sha256(scene.path.read_bytes()).hexdigest()!=trace.metadata['scene_sha256']:raise RuntimeError('Current native scene differs from recorded physics')
    if abs(episode.duration-trace.time[-1])>trace.metadata['timestep']*1.1:raise RuntimeError('Recorded horizon differs from accepted schedule')
    matrix=json.loads((root/task_id/'ablation-results.json').read_text())['variants'];data=export_full(episode,trace,report,scene,web,variant=variant,ablation_results=matrix,dataset_id=dataset_id,recording_metadata={'title':title} if title else None);print(data['id'],report['execution_passed'],len(data['times']))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',type=Path,required=True);parser.add_argument('--task',choices=['panel','box','assembly'],required=True);parser.add_argument('--variant',default='full');parser.add_argument('--web',type=Path,default=Path('web'));parser.add_argument('--dataset-id');parser.add_argument('--title');args=parser.parse_args();export_recording(args.root,args.task,args.variant,args.web,dataset_id=args.dataset_id,title=args.title)
