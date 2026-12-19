"""Audit matched native replays. Keep compact evidence, not raw million-row traces."""
import argparse
import hashlib
import json
from pathlib import Path
from shutil import copyfile

import numpy as np

from contact_transfer.full_recording import write_json


CASES = {'panel': 1, 'box': 4, 'assembly': 5}
METHODS = ('ipopt', 'ci-ddp', 'ci-mpc')


def read(path):
    return json.loads(path.read_text())


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(2**20),b''):
            digest.update(block)
    return digest.hexdigest()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify_suffixes(directory, trajectory, updates):
    """Independently match each issued suffix to its measurement and previous plan."""
    with np.load(trajectory, allow_pickle=False) as initial:
        previous = {key: initial[key] for key in initial.files if key.startswith('impulse_')}
        goal, clock = initial['q'][-1], initial['dt']
    checks = []
    for update in updates:
        k = update['knot']
        path = directory / f'feedback-{k}.npz'
        with np.load(path, allow_pickle=False) as suffix:
            state = np.r_[suffix['q'][0], suffix['v'][0]]
            error = float(np.max(abs(state - suffix['measurement'])))
            require(error <= 2e-6 and np.max(abs(suffix['q'][-1] - goal)) <= 2e-5
                    and np.max(abs(suffix['v'][-1])) <= 2e-5, 'Wrong feedback boundary')
            require(suffix['dt'].shape == clock[k:].shape
                    and np.max(abs(suffix['dt'] - clock[k:])) <= 1e-9, 'Changed feedback clock')
            change = max(float(np.max(abs(suffix[key] - values[k:])))
                         for key, values in previous.items())
            require(change > 0 and np.isclose(change, update['max_impulse_change'],
                                               atol=1e-12, rtol=1e-9), 'Wrong contact update')
            for key, values in previous.items():
                values[k:] = suffix[key]
        checks.append(dict(knot=k, sha256=sha(path), state_error_inf=error,
                           max_impulse_change=change))
    return checks


def collect(directory, task, method, destination, timing=None):
    idx = CASES[task]
    dest = destination / task / method
    dest.mkdir(parents=True,exist_ok=True)
    row = dict(task=task, index=idx, method=method, planned=False,
               executed=False, passed=False, attempted=True)
    filtered = method=='ci-mpc-filtered'
    if filtered:
        method = 'ci-mpc'
    for pattern in ('*.json','*.npz'):
        for src in directory.glob(pattern):
            copyfile(src,dest/src.name)
    if (directory/'failure.json').exists():
        failure = read(directory/'failure.json')
        require((failure['task'],failure['method'],failure['new_interval'])==(task,method,idx),
                'Wrong failure record')
        row.update(failure=failure['reason'],initial_cpu_s=failure['cpu_seconds'],
                   initial_wall_s=failure['seconds'])
        return row
    opt = read(directory/'optimization.json')
    trajectory = directory/'new-interval.npz'
    require((opt['task'],opt['method'],opt['new_interval'])==(task,method,idx),
            'Wrong task/method/interval')
    require(bool(opt.get('feedback_filter'))==filtered,'Mismatched feedback variant')
    require(opt['steps']==16 and opt['seed']==opt['continuation']['initial_seed']=='smooth'
            and opt['independent']['passed'] and opt['primal_residual']<=2e-6
            and sha(trajectory)==opt['interval_sha256'], 'Invalid solve or mismatched trajectory')
    names = opt['continuation']['per_contact_force_coordinates']
    with np.load(trajectory,allow_pickle=False) as a:
        meta = json.loads(str(a['metadata_json']))
        require(meta['objective']==opt['objective'], 'Wrong objective')
        endpoints = a['q'][[0,-1]]
        require(np.max(abs(a['v'][[0,-1]]))<=2e-5,'Nonzero endpoint velocity')
        durations = a['dt']
        if task=='assembly':
            row['shoulder_normal_N'] = {
                key[8:]:(a[key][:,2]/durations).tolist() for key in a.files
                if key.startswith('impulse_shoulder_')}
        samples = []
        for trial, folder in enumerate(timing or ()):
            cold = read(folder/'timing.json')
            require((cold['method'],cold['task'],cold['index'])==(method,task,idx)
                    and cold['independent']['passed'] and cold['seed']=='smooth',
                    'Invalid timing comparison')
            with np.load(folder/'trajectory.npz',allow_pickle=False) as b:
                require(set(a.files)-{'metadata_json'}==set(b.files),'Incomplete decision vector')
                difference = max(float(np.max(abs(b[key]-a[key]))) for key in b.files)
            require(difference<2e-5 and abs(cold['objective']-opt['objective'])<1e-6,
                    'Timing run differs from physical plan')
            cold['repeat_max_difference']=difference
            samples.append(cold)
            write_json(dest/f'timing-{trial+1}.json',cold)
        if samples:
            for key in ('initial_sha256','nx','ng'):
                require(all(v[key]==samples[0][key] for v in samples),'Mismatched repetitions')
                row[key]=samples[0][key]
            row['timing_repeats']=len(samples)
            for key in ('solver_cpu_s','solver_wall_s','total_cpu_s','total_wall_s'):
                values=[v[key] for v in samples]
                row[key]=dict(median=float(np.median(values)),min=min(values),max=max(values))
    archive = Path(opt['archive'])/task/'full'
    selected = read(archive/'result.json')['selection']
    case = ''.join(selected['selected_types'])+'_'+''.join(map(str,selected['selected_assignment']))
    candidate = archive/'planning'/case
    for offset in (0,1):
        with np.load(candidate/f'key{idx+offset}.npz',allow_pickle=False) as key:
            require(np.max(abs(key['q']-endpoints[offset]))<=2e-5,'Wrong keyframe')
    with np.load(candidate/f'interval{idx}.npz',allow_pickle=False) as original:
        require(len(original['dt'])==len(durations),'Grid mismatch')
    row.update(planned=True,case=case,candidates=names,steps=opt['steps'],
               objective=opt['objective'],duration_s=float(sum(durations)),
               batch_readout=bool(opt.get('batch_readout')),
               initial_cpu_s=opt['cpu_seconds'],initial_wall_s=opt['seconds'],
               iterations=opt['continuation']['motion_iterations'],
               primal=opt['primal_residual'],interval_sha256=opt['interval_sha256'])
    row['optimization_cpu_s']=row['initial_cpu_s']
    if method=='ci-mpc':
        feedback = read(directory/'feedback.json')
        updates = feedback['updates']
        row.update(applied=sum(u['applied'] for u in updates),complete=feedback['all_applied'],
                   feedback_including_projection_cpu_s=sum(u['cpu_seconds'] for u in updates),
                   update_wall_s=[u['seconds'] for u in updates],
                   update_cpu_s=[u['cpu_seconds'] for u in updates])
        if not row['complete']:
            require(bool(updates) and 'reason' in updates[-1],'Unfinished feedback experiment')
            row.update(failure=updates[-1]['reason'],aborted_during_simulation=True)
            row['optimization_cpu_s']=None
            return row
        require([u['knot'] for u in updates]==[4,8,12] and all(
            u['independent']['passed'] and u['geometry_passed'] and u['applied']
            and u['max_impulse_change']>0 for u in updates),'Missing feedback')
        row['optimization_cpu_s']+=sum(u['optimization_cpu_s'] for u in updates)
        row.update(suffixes=verify_suffixes(directory,trajectory,updates),
                   composite_objective=updates[-1]['composite_objective'],
                   feedback_solve_cpu_s=[u['optimization_cpu_s'] for u in updates])
    result = read(directory/'result.json')
    raw = directory/'native'/'execution.npz'
    with np.load(raw,allow_pickle=False) as trace:
        native = json.loads(str(trace['metadata_json']))
        require(native['plan_id']==meta['identity'],'Wrong replay')
        require(abs(float(trace['time'][-1])-result['duration_s'])<1e-8,'Truncated replay')
        if method=='ci-mpc':
            require(native['receding_horizon']==feedback,'Wrong feedback history')
        initial = np.r_[trace['q'][0],trace['object_pose'][0].ravel()]
    require(native['contacts_enabled'] and not any(native[k] for k in (
        'object_actuators','object_pose_prescribed','object_equality_constraints_used',
        'attachments','external_disturbances')) and result['reference_geometry']['passed'],
        'Replay violates passive object or geometry protocol')
    row.update(executed=True,passed=result['execution_passed'],tracking=result['tracking_passed'],
               retention=result['contact_retention_passed'],task_passed=result['task_passed'],
               case_id=native['case_id'],controller=native['controller_configuration'],
               scene_sha256=native['scene_sha256'],timestep=native['timestep'],
               compiled_model_sha256=native['compiled_model_sha256'],
               initial_condition=hashlib.sha256(initial.astype('<f8').tobytes()).hexdigest(),
               engine=native['engine_version'],trace_sha256=sha(raw))
    return row


def summarize(rows,methods=METHODS):
    totals={}
    for method in methods:
        group=[r for r in rows if r['method']==method]
        require(sorted(r['task'] for r in group)==sorted(CASES),'Missing or duplicate trials')
        totals[method]={key:sum(int(r[key]) for r in group)
                        for key in ('attempted','planned','executed','passed')}
    for task in CASES:
        group=[r for r in rows if r['task']==task]
        for field in ('case','candidates','case_id','controller','timestep','initial_condition',
                      'engine','initial_sha256','nx','ng','scene_sha256','compiled_model_sha256'):
            values=[r[field] for r in group if field in r]
            require(all(v==values[0] for v in values),f'Mismatch for {task} {field}')
        baseline=next(r for r in group if r['method']=='ipopt')
        for row in group:
            if baseline['planned'] and row['planned']:
                row['objective_change_percent']=100*(row['objective']/baseline['objective']-1)
    return dict(totals=totals,trials=rows)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,required=True)
    cli.add_argument('--timing',type=Path,action='append')
    cli.add_argument('--filtered',action='store_true')
    cli.add_argument('--batch',type=Path,action='append')
    cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args()
    methods = METHODS+('ci-mpc-filtered',) if args.filtered else METHODS
    rows=[]
    args.output.mkdir(parents=True,exist_ok=False)
    for task in CASES:
        for method in methods:
            directory=args.root/f'{task}-{method}'
            timing=[p/f'{task}-{method}' for p in args.timing or ()] if method in ('ipopt','ci-ddp') else []
            row=collect(directory,task,method,args.output,timing)
            rows.append(row)
            if not row['planned']:
                continue
            reference=args.root/f'{task}-ci-ddp'/'new-interval.npz'
            if method.startswith('ci-mpc') and reference.exists():
                error=compare_arrays(reference,directory/'new-interval.npz')
                require(error<=2e-5,'MPC initial solve differs from DDP')
                row['initial_ddp_max_difference']=error
            if method=='ci-ddp' and args.batch:
                runs=[]
                for trial, path in enumerate(args.batch):
                    folder=path/f'{task}-{method}'
                    info=read(folder/'timing.json')
                    require(info['batch_readout'] and info['independent']['passed']
                            and info['initial_sha256']==row['initial_sha256'],'Incompatible batch run')
                    error=compare_arrays(reference,folder/'trajectory.npz')
                    require(error<=2e-5 and abs(info['objective']-row['objective'])<1e-6,
                            'Batch readout changes trajectory')
                    info['max_difference']=error
                    write_json(args.output/task/method/f'batch-{trial+1}.json',info)
                    runs.append(info)
                row['batch_max_difference']=max(r['max_difference'] for r in runs)
                for key in ('solver_cpu_s','solver_wall_s','total_cpu_s','total_wall_s'):
                    values=[v[key] for v in runs]
                    row['batch_'+key]=dict(median=float(np.median(values)),min=min(values),max=max(values))
    write_json(args.output/'summary.json',summarize(rows,methods))


def compare_arrays(reference,candidate):
    with np.load(reference,allow_pickle=False) as a, np.load(candidate,allow_pickle=False) as b:
        keys=set(a.files)-{'metadata_json'}
        require(keys==set(b.files)-{'metadata_json'},'Different quantities')
        return max(float(np.max(abs(a[k]-b[k]))) for k in keys)


if __name__=='__main__':
    main()
