"""Compare two matched 2F-85 replays using the applied native joint efforts."""
import argparse
import json
from pathlib import Path

import numpy as np

from contact_transfer.full_recording import write_json


def read(directory):
    report = json.loads((directory/'result.json').read_text())
    with np.load(directory/'native'/'execution.npz', allow_pickle=False) as trace:
        meta = json.loads(str(trace['metadata_json']))
        for k,v in report['native'].items():
            if k != 'initial_pose_sha256' and meta[k]!=v:
                raise ValueError(f'Report differs from native trace at {k}')
        data = {k:trace[k] for k in ('time','q_reference','q','object_pose','torque')}
    if (len(data['time']) != len(data['torque'])+1 or
            not all(np.isfinite(v).all() for v in data.values())):
        raise ValueError('Invalid trace samples')
    duration = meta['controller_configuration'].pop('release_duration_s',0.)
    return data,meta,duration,report


def compare(before, after):
    a,ma,ta,ra = read(before)
    b,mb,tb,rb = read(after)
    # reference_id also hashes source files used by the interpolation cache.
    # Require exact equality of the executed reference arrays across builds.
    cache_ids = [m.pop('reference_id') for m in (ma,mb)]
    if ta!=0. or not np.isfinite(tb) or tb<=0. or ma!=mb:
        raise ValueError('Expected matched baseline and ramp with identical native inputs')
    for key in ('time','q_reference'):
        if not np.array_equal(a[key],b[key]):
            raise ValueError(f'Unmatched {key}')
    drivers = [i for i,name in enumerate(ma['joint_names']) if name.endswith('_driver_joint')]
    if not drivers or any(ma['actuator_modes'][i]!='position' for i in drivers):
        raise ValueError('Missing position-driven gripper')
    changed = np.flatnonzero(np.any(np.abs(a['torque']-b['torque'])>1.e-10,axis=1))
    if not len(changed):
        raise ValueError('No measurable change in applied torque')
    k = int(changed[0])
    if not np.any(abs(a['torque'][k,drivers]-b['torque'][k,drivers])>1.e-10):
        raise ValueError('First change was outside the gripper')
    for key in ('q','object_pose'):
        if not np.allclose(a[key][:k+1],b[key][:k+1],rtol=0.,atol=1.e-10):
            raise ValueError(f'Unmatched pre-release {key}')

    def metrics(trace, report):
        tau = np.abs(trace['torque'])
        return dict(execution_passed=report['execution_passed'],
                    effort_limit_events=report['effort_limit_events'],
                    drivers={ma['joint_names'][i]:dict(peak_Nm=float(tau[:,i].max()),
                            peak_from_change_Nm=float(tau[k:,i].max())) for i in drivers})

    return dict(plan_id=ma['plan_id'], reference_cache_ids=cache_ids, samples=len(a['torque']), release_duration_s=tb,
                first_effort_difference_s=float(a['time'][k]), before=metrics(a,ra), after=metrics(b,rb))


def release_samples(before, after, report, path):
    """One coupled gripper. Control-log time may lag physical separation by a step."""
    samples = []
    for directory, label in ((before,'before'),(after,'after')):
        trace,meta,_,_ = read(directory)
        log = json.loads((directory/'native'/'control.json').read_text())
        times = np.array([r['time'] for r in log])
        if len(times)!=len(trace['torque']) or not np.allclose(times,trace['time'][:-1],
                                                              rtol=0.,atol=1.e-8):
            raise ValueError('Control log is not aligned with applied torques')
        drivers = [meta['joint_names'].index(n) for n in report[label]['drivers']]
        grippers = [i for i,f in enumerate(log[0]['jaw_force']) if len(f)==2]
        if len(grippers)!=1 or len(drivers)!=2:
            raise ValueError('The release plot requires one coupled gripper')
        effort = np.max(abs(trace['torque'][:,drivers]),axis=1)
        force = np.array([max(r['jaw_force'][grippers[0]]) for r in log])
        if not np.isfinite(force).all() or not np.any(force>.1):
            raise ValueError('Missing or invalid measured jaw force')
        elapsed = 1000*(trace['time'][:-1]-report['first_effort_difference_s'])
        report[label]['last_sample_above_0p1_N_ms'] = float(elapsed[force>.1][-1])
        window = (elapsed>=-20.00001) & (elapsed<=1000*report['release_duration_s']+20.00001)
        if not samples:
            samples.append(elapsed[window])
        samples.extend([effort[window],force[window]])
    path.parent.mkdir(parents=True,exist_ok=True)
    np.savetxt(path,np.column_stack(samples),delimiter=',',fmt='%.10g',comments='',
               header='time_ms,step_peak_abs_Nm,step_peak_jaw_N,ramp_peak_abs_Nm,ramp_peak_jaw_N')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('before','after','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--samples-csv',type=Path)
    args = parser.parse_args()
    report = compare(args.before,args.after)
    if args.samples_csv:
        release_samples(args.before,args.after,report,args.samples_csv)
    write_json(args.output,report)
