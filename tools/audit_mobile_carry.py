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


def audit(folder, *, coupled, feedback, control=None, reserve=None, expected_pulses=()):
    with TemporaryDirectory() as tmp:
        return _audit(folder,Path(tmp),coupled,feedback,control,reserve,expected_pulses)


def _audit(folder,tmp,coupled,feedback,control,reserve,expected_pulses=()):
    case = read_json(folder/'case.json')
    settings = read_json(folder/'planning.json')
    report = read_json(folder/'report.json')
    if case['native_point_mu'] != case['optimization']['point_mu']:
        raise ValueError('Point friction mismatch')
    drive = None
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
    if 'rolling_pmi' in settings:
        from contact_transfer.rolling_pmi import with_rolling_pmi
        if not coupled or not feedback or control is None:
            raise ValueError('Expected rolling PMI in a guarded coupled carry')
        plan = with_rolling_pmi(plan)
        with np.load(folder/'rolling.npz') as recorded:
            for name, array in plan.rolling.arrays().items():
                np.testing.assert_allclose(recorded[name],array,atol=1.e-8,rtol=0.)
        same(settings['rolling_pmi'],plan.rolling.checks,('cells','refinements','seed_id'))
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
            or meta['external_disturbances'] != json.loads(json.dumps([p.to_dict() for p in expected_pulses]))
            or meta['plan_id'] != plan.plan_id()
            or meta['case_id'] != sha256(json.dumps(case,sort_keys=True).encode()).hexdigest()
            or meta.get('point_admittance',False) != feedback
            or report.get('point_admittance',False) != feedback
            or report['ground_reactions_optimized'] != coupled
            or report['equality_constraints_used'] or report['duration_seconds'] != t[-1]):
        raise ValueError('Wrong experiment or plan')
    extra={}
    if meta.get('guard')!=report.get('guard') or meta.get('guard')!=(control or {}).get('guard'):
        raise ValueError('Unexpected servo protection')
    if coupled and settings['whole_body']['settings'].get('tracking_reserve')!=reserve:
        raise ValueError('Unexpected drive reserve')
    if control is not None:
        from contact_transfer.execution import ExecutionTrace
        from contact_transfer.mobile_panel import mobile_report
        from contact_transfer.servo_reserve import check_effort
        same(meta,control,control.keys())
        same(report,meta,('guard','admittance_time_constant_s','servo_reserve'))
        if digest(folder/'scene.xml')!=meta['scene_sha256']:
            raise ValueError('Different mobile scene')
        physical=ExecutionTrace.load(f)
        checks=check_effort(np.r_[model.rby.effort,model.panda.effort],physical)
        rescored,_=mobile_report(plan,physical)
        same(rescored,report,('force_checks','keyframe_errors','carrying_contact_fraction',
             'base_travel_m','wheel_odometry_error_m','jig_support_final_N','max_drive_error_m'))
        if (checks!=report['joint_check'] or rescored['execution_passed']!=report['tracking_contact_passed']
                or report['execution_passed']!=(rescored['execution_passed'] and checks['passed'])):
            raise ValueError('Mobile checks do not match raw measurements')
        extra=dict(control=control,tracking_reserve=reserve,max_effort_ratio=checks['max_ratio'],
                   saturated_samples=sum(checks['saturated_samples']),limiting_joint=checks['limiting_joint'],
                   peak_requested_ratio=max(meta['servo_reserve']['peak_requested_ratio']),
                   base_travel_m=rescored['base_travel_m'],max_drive_error_m=rescored['max_drive_error_m'],
                   wheel_odometry_error_m=rescored['wheel_odometry_error_m'])
    return dict(**extra,plan_id=meta['plan_id'],case_id=meta['case_id'],execution_sha256=digest(f),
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
