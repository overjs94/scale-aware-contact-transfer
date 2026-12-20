"""Recheck a saved nominal trial without changing its original report or snapshots."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from contact_transfer.equation_contract import audit_episode
from contact_transfer.full_execution import FullEpisode
from contact_transfer.full_recording import write_json
from contact_transfer.full_scene import build_scene
from contact_transfer.spherical_tool import specification
from export_full_recording import load_recorded_plan


def read(path):
    return json.loads(path.read_text())


def evidence(folder):
    path = folder/'native/execution.npz'
    if not path.exists():
        return read(folder/'trace-summary.json')
    with np.load(path, allow_pickle=False) as data:
        meta = json.loads(str(data['metadata_json']))
        info = {k: meta[k] for k in (
            'engine', 'engine_version', 'case_id', 'plan_id', 'timestep', 'scene_sha256',
            'compiled_model_sha256', 'contacts_enabled', 'object_pose_prescribed',
            'object_equality_constraints_used', 'attachments', 'free_object_roots',
            'object_actuators', 'external_disturbances', 'controller_configuration')}
        info.update(samples=len(data['time']), end_time_s=float(data['time'][-1]),
                    execution_sha256=sha256(path.read_bytes()).hexdigest())
    return info


def audit(root, task, work):
    folder = root/task/'full'
    trace = evidence(folder)
    p, keys, intervals, contacts, report = load_recorded_plan(root, task, model_directory=work/'models')
    selection = report['selection']
    candidate = ''.join(selection['selected_types'])+'_'+''.join(map(str,selection['selected_assignment']))
    plan = folder/'planning'/candidate
    episode = FullEpisode(p, keys, intervals, contacts)
    if episode.identity() != (trace['case_id'], trace['plan_id']):
        raise ValueError("Trial inputs differ from the saved execution")
    scene = build_scene(p, work/'scene.xml', timestep=trace['timestep'], contacts_enabled=True)
    if sha256(scene.path.read_bytes()).hexdigest() != trace['scene_sha256']:
        raise ValueError("Scene does not match the simulation")
    if (not trace['contacts_enabled'] or trace['free_object_roots'] < 1 or
        any(trace[k] for k in ('object_pose_prescribed', 'object_equality_constraints_used',
                               'attachments', 'object_actuators', 'external_disturbances'))):
        raise ValueError("Not a passive, undisturbed experiment")
    if abs(episode.duration - trace['end_time_s']) > trace['timestep'] * 1.1:
        raise ValueError("Incomplete simulation")
    tool = specification()
    for spec in p.specs:
        if spec['kind'] == 'P' and spec['point_tool_profile']['urdf_sha256'] != tool['urdf_sha256']:
            raise ValueError("Not the current spherical tool")
    for k in range(len(keys)):
        record = read(plan/f'key{k}-validation.json')
        if not record['independent']['passed'] or record['geometry_violations']:
            raise ValueError(f"Rejected keyframe {k}")
    rows = []
    for k, r in enumerate(intervals):
        record = read(plan/f'interval{k}-validation.json')
        attempts = read(plan/f'interval{k}-mesh-attempts.json')
        if (not record['independent']['passed'] or not record['reference_geometry']['passed']
                or not r.full_geometry_checked or not attempts[-1]['accepted']
                or attempts[-1]['nodes'] != len(r.dt)
                or np.max(abs(r.q[[0,-1]] - np.stack([keys[k].q, keys[k+1].q]))) > 2e-5):
            raise ValueError(f"Rejected interval {k}")
        c = r.continuation
        rows.append(dict(index=k, steps=len(r.dt), method=r.objective_mode, objective=r.objective,
                         backend=c['interval_backend'], iterations=c.get('motion_iterations'),
                         structure=c.get('structure'), residual=r.primal_residual,
                         wall_s_including_retries=sum(a['wall_time_s'] for a in attempts)))
    contract = audit_episode(episode)
    return dict(task=task, candidate=candidate, tool=tool, keyframes=len(keys),
                intervals=rows, transition_objective=sum(r.objective for r in intervals),
                selection_objective=selection['objective'], trace=trace,
                original_stage_verdict=report['equation_contract']['full_framework_stage_execution'],
                rechecked_contract=contract, execution_passed=report['execution_passed'],
                task_metrics=report['task_metrics'], contact_retention=report['maintained_contact_fraction'],
                passed=bool(contract['full_framework_stage_execution'] and report['execution_passed']
                            and report['reference_geometry']['passed'] and report['new_physical_trial_executed']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('docs/validation/short-tip/plans'))
    parser.add_argument('--task', choices=('panel', 'box', 'assembly'), required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with TemporaryDirectory() as scratch:
        result = audit(args.root, args.task, Path(scratch))
    write_json(args.output, result)
    print(result['candidate'], result['passed'], result['task_metrics'])
    raise SystemExit(0 if result['passed'] else 1)
