"""Bind matched mobile executions to their shared models and exact saved commands."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from contact_transfer.full_recording import write_json
from contact_transfer.mobile_carry import Drive, validate_drive
from contact_transfer.mobile_panel import MobileCase, MobilePlan
from report_sequences import digest, read_json, same


def audit(folder, *, coupled, feedback):
    case = read_json(folder/'case.json')
    settings = read_json(folder/'planning.json')
    report = read_json(folder/'report.json')
    if case['native_point_mu'] != case['optimization']['point_mu']:
        raise ValueError('Point friction mismatch')
    drive = None
    with TemporaryDirectory() as tmp:
        model = MobileCase.load(shared_tool_directory=Path(tmp))
        model.data['native_point_mu'] = model.data['optimization']['point_mu']
        if model.data != case:
            raise ValueError('Different mobile task')
        if coupled:
            with np.load(folder/'drive.npz') as d:
                drive = Drive(*(d[k] for k in ('time','x','speed','acceleration','ground')),
                              settings['whole_body'])
        with np.load(folder/'plan.npz') as p:
            plan = MobilePlan(model,*(p[k] for k in ('time','q','v','a','reactions','torque')),
                              settings['residual'],settings['source'],settings['workspace'],drive)
        if coupled:
            validate_drive(plan)
            if plan.plan_id() != settings['plan_id'] or plan.plan_id() != report['plan_id']:
                raise ValueError('Drive command changed')
    f = folder/'execution.npz'
    with np.load(f) as trace:
        meta = json.loads(str(trace['metadata_json']))
        t = trace['time']
        state = np.r_[trace['q'][0],trace['object_pose'][0].ravel()]
        if (not np.allclose(np.diff(t),case['timestep'],atol=1e-10,rtol=0)
                or abs(t[0])>1e-10 or abs(t[-1]-case['duration'])>1e-8
                or not np.isfinite(trace['q']).all() or not np.isfinite(trace['object_pose']).all()):
            raise ValueError('Incomplete mobile execution')
    if (meta['attachments'] or meta['mobile_base_pose_prescribed'] or meta['object_pose_prescribed']
            or meta['external_disturbances'] or meta['plan_id'] != plan.plan_id()
            or meta['case_id'] != sha256(json.dumps(case,sort_keys=True).encode()).hexdigest()
            or meta.get('point_admittance',False) != feedback
            or report.get('point_admittance',False) != feedback
            or report['ground_reactions_optimized'] != coupled
            or report['equality_constraints_used'] or report['duration_seconds'] != t[-1]):
        raise ValueError('Wrong experiment or plan')
    return dict(plan_id=meta['plan_id'],case_id=meta['case_id'],execution_sha256=digest(f),
                compiled_model_sha256=meta['compiled_model_sha256'],timestep=meta['timestep'],
                engine_version=meta['engine_version'],scene_sha256=meta['scene_sha256'],
                actuator_modes=meta['actuator_modes'],point_admittance=feedback,
                admittance_time_constant_s=meta.get('admittance_time_constant_s'),
                initial_state_sha256=sha256(state.astype('<f8').tobytes()).hexdigest(),
                ground_reactions_optimized=coupled,force_checks=report['force_checks'],
                max_translation_m=max(e['translation_m'] for e in report['keyframe_errors']),
                jig_support_final_N=report['jig_support_final_N'],passed=report['execution_passed'])


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ('seed','drive','feedback','output'):
        cli.add_argument('--'+name,type=Path,required=True)
    args = cli.parse_args()
    rows = dict(seed=audit(args.seed,coupled=False,feedback=False),
                drive=audit(args.drive,coupled=True,feedback=False),
                feedback=audit(args.feedback,coupled=True,feedback=True))
    for key in ('drive','feedback'):
        same(rows['seed'],rows[key],('case_id','compiled_model_sha256','scene_sha256','actuator_modes',
                                    'timestep','engine_version','initial_state_sha256'))
    same(rows['drive'],rows['feedback'],('plan_id',))
    write_json(args.output,rows)
