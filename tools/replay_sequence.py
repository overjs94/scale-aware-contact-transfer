"""Verify and execute only complete, freshly optimized sequences."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np

from contact_transfer.full_assessment import assess
from contact_transfer.full_execution import FullEpisode,run_full_episode
from contact_transfer.full_recording import load_interval,write_json
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.trajectory import interval_structure
from contact_transfer.full_validation import validate_interval
from benchmark_sequence import DEFAULT_ROOT
from export_full_recording import load_recorded_plan


def replay(root, folder, out):
    plan=json.loads((folder/'planning.json').read_text())
    if not plan['planned']:
        raise ValueError('Cannot execute a partial solve')
    out.mkdir(parents=True,exist_ok=False)
    p, keys, _, _, _=load_recorded_plan(root,plan['task'],model_directory=out/'models')
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    results,contacts,structure=[],[],[]
    if [r['index'] for r in plan['intervals']] != list(range(len(keys)-1)):
        raise ValueError('Missing or duplicate interval')
    for row in plan['intervals']:
        k=row['index']
        endpoints=np.stack([keys[k].q,keys[k+1].q])
        digest=hashlib.sha256(endpoints.astype('<f8').tobytes()).hexdigest()
        r=load_interval(folder/f'interval{k}.npz',digest)
        cs=interval_contacts(p,k,keys[k],len(r.dt))
        if (not row['passed'] or row['endpoints_sha256']!=digest or row['objective']!=r.objective
                or np.max(abs(r.q[[0,-1]]-endpoints))>2e-5 or not validate_interval(p,r,cs)['passed']):
            raise ValueError(f'Rejected interval {k}')
        if (r.continuation.get('interval_backend',plan['backend'])!=plan['backend']
                or len(r.dt)!=row['steps']):
            raise ValueError(f'Backend or grid mismatch in {k}')
        structure.append(r.continuation.get('structure',interval_structure(cs,len(r.dt))))
        contacts.append(cs)
        results.append(r)
    episode=FullEpisode(p,keys,results,contacts)
    write_json(out/'input.json',dict(task=plan['task'],backend=plan['backend'],case_id=episode.identity()[0],
               plan_id=episode.identity()[1],structure=structure))
    trace,controller,scene,geometry=run_full_episode(episode,out/'native',
        progress=lambda t,d: print(f'{t:.1f}/{d:.1f}',flush=True))
    report=assess(episode,trace,controller,scene,geometry=geometry)
    report['passive_objects']={name:trace.metadata[name] for name in
        ('object_equality_constraints_used','object_actuators','free_object_roots',
         'object_pose_prescribed','attachments','external_disturbances')}
    report['native']={name:trace.metadata[name] for name in
        ('scene_sha256','compiled_model_sha256','timestep','controller_configuration',
         'engine_version','plan_id','case_id','contacts_enabled')}
    report['native']['initial_pose_sha256']=hashlib.sha256(
        np.r_[trace.q[0],trace.object_pose[0].ravel()].astype('<f8').tobytes()).hexdigest()
    write_json(out/'result.json',report)
    print(plan['task'],plan['backend'],report['execution_passed'],report['task_metrics'])
    return report['execution_passed']


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    raise SystemExit(0 if replay(args.root,args.input,args.output) else 1)
