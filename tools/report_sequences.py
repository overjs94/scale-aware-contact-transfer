"""Audit paired sequence solves, serial repeats and native traces.

Folder names identify the experimental design only. Backends, initial
conditions, numerical artifacts and simulator inputs are checked separately.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np

from contact_transfer.full_recording import load_interval,write_json


CASES={'panel':8,'box':7,'assembly':9,'mix':3,'rby':3}
METHODS=('ipopt','ci-ddp')


def same(a,b,fields):
    for key in fields:
        if key not in a or key not in b or a[key]!=b[key]:
            raise ValueError(f'Unmatched {key}')


def read_json(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open('rb') as handle:
        h=sha256()
        for chunk in iter(lambda: handle.read(1<<20),b''):
            h.update(chunk)
        return h.hexdigest()


def validate_trial(folder,case,method,*,policy='auto'):
    trial=read_json(folder/'planning.json')
    rows=trial['intervals']
    if (trial['backend']!=method or not trial['planned'] or
            [r['index'] for r in rows]!=list(range(CASES[case]))):
        raise ValueError(f'Incomplete {case} {method}')
    if case in ('mix','rby'):
        if trial['support']!=('RB5-850E' if case=='mix' else 'Panda'):
            raise ValueError('Wrong support')
    elif trial['task']!=case or trial['policy']!=policy or trial['seed']!='smooth':
        raise ValueError('Wrong case, policy or seed')
    for row in rows:
        k=row['index']
        f=folder/f'interval{k}.npz'
        r=load_interval(f,row.get('endpoints_sha256',row['initial_sha256']))
        meta=r.continuation
        if (not row['passed'] or not row['independent']['passed'] or
                r.objective!=row['objective'] or r.primal_residual!=row['primal'] or
                len(r.dt)!=row['steps'] or meta.get('interval_backend',method)!=method or
                meta.get('initial_seed','smooth')!='smooth'):
            raise ValueError(f'Invalid {f}')
        # Older pilot summaries classified the candidates before elimination.
        # Use the structure recorded in the actual optimized transcription.
        structure=meta.get('structure',row.get('structure'))
        if structure is None:
            structure=read_json(folder/'replay'/'input.json')['structure'][k]
        row.update(structure=structure,interval_sha256=digest(f),
                   method=r.objective_mode,duration_s=float(sum(r.dt)),
                   motion_iterations=meta.get('motion_iterations'))
    for field,out in (('objective','objective'),('total_cpu_s','total_cpu_s'),
                      ('total_wall_s','total_wall_s'),('solver_cpu_s','solver_cpu_s'),
                      ('solver_wall_s','solver_wall_s')):
        value=sum(row[field] for row in rows)
        if not np.isfinite(value) or value!=trial.get(out,value):
            raise ValueError(f'Invalid aggregate {field}')
        trial[out]=value
    return trial


def check_pair(a,b):
    same(a,b,('task','seed','policy','keyframes') if 'task' in a else ('support','source'))
    if len(a['intervals'])!=len(b['intervals']):
        raise ValueError('Different interval counts')
    for x,y in zip(a['intervals'],b['intervals']):
        same(x,y,('index','steps','initial_sha256','nx','ng','method','structure'))
        if 'task' in a:
            same(x,y,('endpoints_sha256','start','end','candidates'))


def compare_decisions(first,second,n):
    """Compare all stored physical arrays, including gripper apertures."""
    delta=0.
    for k in range(n):
        name=f'interval{k}.npz'
        with np.load(first/name,allow_pickle=False) as a,np.load(second/name,allow_pickle=False) as b:
            if set(a.files)!=set(b.files):
                raise ValueError('Different trajectory fields')
            for field in set(a.files)-{'metadata_json'}:
                x,y=a[field],b[field]
                if x.shape!=y.shape or not np.allclose(x,y,atol=2e-5,rtol=0):
                    raise ValueError(f'Different repeat solution in {name} {field}')
                delta=max(delta,float(np.max(abs(x-y),initial=0.)))
    return delta


def native(folder,case,method,plan,control='feedforward',*,material=False,run_folder=None,
           admittance_time_constant_s=.4,archive_root=None,expected_disturbances=(),realized_keys=None):
    mobile=case in ('mix','rby')
    replay=run_folder or folder/('material' if material else ('replay' if control=='feedforward' else control))
    result=read_json(replay/'result.json')
    f=(replay if mobile else replay/'native')/'execution.npz'
    with np.load(f,allow_pickle=False) as trace:
        meta=json.loads(str(trace['metadata_json']))
        initial=np.r_[trace['q'][0],trace['object_pose'][0].ravel()].astype('<f8')
        time=trace['time']
    report=result if mobile else result['native']
    same(report,meta,('plan_id','case_id','scene_sha256','compiled_model_sha256','timestep',
                      'engine_version','actuator_modes' if mobile else 'controller_configuration'))
    if (report['initial_pose_sha256']!=sha256(initial.tobytes()).hexdigest()
            or meta['attachments'] or meta['object_pose_prescribed']
            or not np.allclose(np.diff(time),meta['timestep'],rtol=0,atol=1e-10)
            or abs(result['duration_s']-time[-1])>1e-9):
        raise ValueError('Invalid native trace')
    if mobile:
        if (meta['mobile_base_pose_prescribed'] or abs(time[-1]-8.)>1e-5
                or meta.get('lift_control','feedforward')!=control):
            raise ValueError('Invalid mobile trial')
        from contact_transfer.execution import ExecutionTrace
        from contact_transfer.transfer_lift import measured_envelopes,MobileCase
        if control=='admittance':
            # Traces before the option was introduced used a fixed 0.4 s.
            key='admittance_time_constant_s'
            if (not np.isfinite(admittance_time_constant_s) or admittance_time_constant_s<=0
                    or meta.get(key)!=result.get(key)
                    or meta.get(key,.4)!=admittance_time_constant_s):
                raise ValueError('Unmatched point admittance time constant')
        data=MobileCase.load().data
        mu=data['optimization']['point_mu'] if material else .9
        if result.get('native_point_mu',.9)!=mu:
            raise ValueError('Wrong material profile')
        physical=ExecutionTrace.load(f)
        checks=measured_envelopes(data,plan['source'],physical)
        tracking=result.get('tracking_contact_passed',result['execution_passed'])
        result.update(control=control,envelopes=checks,tracking_contact_passed=tracking,native_point_mu=mu,
                      execution_passed=tracking and all(v['passed'] for v in checks.values()))
        if 'guard' in meta or 'guard' in result:
            from contact_transfer.transfer_lift import setup
            from replay_lift import joint_check
            from run_sequence import SUPPORT
            same(result,meta,('guard','servo_reserve'))
            with TemporaryDirectory() as tmp:
                problem=setup(Path(tmp),SUPPORT[case],plan['config'])
                measured=joint_check(problem,physical)
            if result.get('joint_check')!=measured:
                raise ValueError('Unmatched joint effort report')
            result['execution_passed'] &= measured['passed']
    else:
        inp=read_json(replay/'input.json')
        same(inp,meta,('case_id','plan_id'))
        if (inp['backend']!=method or inp['task']!=case or not meta['contacts_enabled']
                or meta['object_equality_constraints_used'] or meta['object_actuators']
                or meta['external_disturbances']!=list(expected_disturbances) or meta['free_object_roots']<1):
            raise ValueError('Wrong execution profile')
        # Recompute FullEpisode.identity from the trajectories and archived
        # keyframe interface positions and rotations used by the controller.
        h=sha256()
        for row in plan['intervals']:
            r=load_interval(folder/f"interval{row['index']}.npz",row['endpoints_sha256'])
            for a in (r.q,r.v,r.tau,r.dt):
                h.update(np.asarray(a,dtype='<f8').tobytes())
            for key in sorted(r.impulses):
                h.update(key.encode())
                h.update(r.impulses[key].tobytes())
        archive=Path('docs/validation/research_2026-11-24/plans')/case/'full'
        if 'input_report_sha256' in plan:
            sources = ((Path(archive_root)/case/'full',) if archive_root is not None else
                       (Path('docs/validation/short-tip/plans')/case/'full', archive))
            archive = next((src for src in sources if (src/'result.json').is_file()
                            and digest(src/'result.json') == plan['input_report_sha256']), None)
            if archive is None:
                raise ValueError('Unknown input archive for this solver run')
        selection=read_json(archive/'result.json')['selection']
        candidate=''.join(selection['selected_types'])+'_'+''.join(map(str,selection['selected_assignment']))
        directory=archive/'planning'/candidate if realized_keys is None else realized_keys
        for k in range(plan['keyframes']):
            with np.load(directory/f'key{k}.npz',allow_pickle=False) as key:
                for name in ('positions','rotations'):
                    h.update(np.asarray(key[name],dtype='<f8').tobytes())
        if h.hexdigest()!=meta['plan_id']:
            raise ValueError('Trace used a different plan')
    result['execution_sha256']=digest(f)
    return result,initial


def audit_compact(root, case):
    """Require both complete solves, the same problem and two passive replays."""
    rows = {}
    for method in METHODS:
        folder = root / case / method
        plan = validate_trial(folder,case,method,policy='compact')
        result, state = native(folder,case,method,plan)
        scope = result['scope']
        same(plan,scope,('input_report_sha256',))
        if (not scope['full_reoptimization'] or scope['archived_indices'] or
                scope['fresh_indices'] != list(range(CASES[case]))):
            raise ValueError('Substitution in full sequence')
        if method == METHODS[0]:
            reference, initial, trace = plan, state, result['native']
        else:
            check_pair(reference,plan)
            same(reference,plan,('input_report_sha256','budget'))
            same(trace,result['native'],('case_id','scene_sha256','compiled_model_sha256',
                                        'timestep','engine_version','controller_configuration'))
            if not np.allclose(initial,state,rtol=0,atol=2e-5):
                raise ValueError('Unmatched initial states')
        rows[method] = dict(objective=plan['objective'],total_cpu_s=plan['total_cpu_s'],
                            solver_cpu_s=plan['solver_cpu_s'],total_wall_s=plan['total_wall_s'],
                            intervals=len(plan['intervals']),plan_id=result['native']['plan_id'],
                            execution_sha256=result['execution_sha256'],
                            max_initial_delta=float(np.max(abs(initial-state))),
                            task_metrics=result['task_metrics'],passed=result['execution_passed'])
    return rows


def audit(root,case,out):
    mobile=case in ('mix','rby')
    stats,inputs,plans,repeats,states,materials={},{},[],[],[],[]
    for method in METHODS:
        folder=root/(('' if mobile else 'full-')+case+'-'+method)
        timing=root/'timing'/case/method
        plan=validate_trial(folder,case,method)
        repeat=validate_trial(timing,case,method)
        check_pair(plan,repeat)
        delta=compare_decisions(folder,timing,CASES[case])
        if abs(plan['objective']-repeat['objective'])>1e-6:
            raise ValueError('Different objective on repeat')
        result,initial=native(folder,case,method,plan)
        inputs[method]=result if mobile else result['native']
        plans.append(plan)
        repeats.append(repeat)
        states.append(initial)
        stats[method]=dict(objective=plan['objective'],max_repeat_abs_difference=delta,
            max_primal=max(r['primal'] for r in plan['intervals']),
            repeat_cpu_s=repeat['total_cpu_s'],repeat_wall_s=repeat['total_wall_s'],
            repeat_solver_cpu_s=repeat['solver_cpu_s'],physics_s=result['duration_s'],
            execution_passed=result['execution_passed'],
            metrics=(dict(final_error_m_rad=result['keyframe_errors_m_rad'][-1],
                          support_peak_Nm=result['support_peak_Nm']) if mobile else result['task_metrics']))
        d=out/case/method
        write_json(d/'planning.json',plan)
        write_json(d/'timing.json',repeat)
        write_json(d/'execution.json',result)
        if mobile:
            from replay_lift import assemble,setup
            config=read_json(Path('configs/transfer-lift.json'))
            with TemporaryDirectory() as tmp:
                p=setup(Path(tmp),'rb5' if case=='mix' else 'panda',config)
                command=assemble(p,folder,plan)
                identifier=sha256(command.q.tobytes()+command.v.tobytes()+command.reactions.tobytes())
                if identifier.hexdigest()!=result['plan_id']:
                    raise ValueError('Wrong handover command in execution')
            alternative,_=native(folder,case,method,plan,'admittance')
            same(alternative,result,('plan_id','case_id','initial_pose_sha256','scene_sha256',
                                     'compiled_model_sha256','engine_version','timestep','actuator_modes'))
            write_json(d/'admittance.json',alternative)
            material,_=native(folder,case,method,plan,'admittance',material=True)
            same(material,result,('plan_id','initial_pose_sha256','engine_version','timestep','actuator_modes'))
            if material['scene_sha256']==result['scene_sha256']:
                raise ValueError('Friction change did not reach MuJoCo')
            materials.append(material)
            write_json(d/'material.json',material)
            stats[method].update(tracking_contact_passed=result['tracking_contact_passed'],
                                  admittance_tracking_contact_passed=alternative['tracking_contact_passed'],
                                  admittance_execution_passed=alternative['execution_passed'],
                                  material_tracking_contact_passed=material['tracking_contact_passed'],
                                  material_execution_passed=material['execution_passed'])
        for k in range(CASES[case]):
            name=f'interval{k}.npz'
            shutil.copyfile(folder/name,d/name)
    check_pair(*plans)
    check_pair(*repeats)
    if mobile:
        same(*materials,('case_id','scene_sha256','compiled_model_sha256','native_point_mu'))
    same(*inputs.values(),('scene_sha256','compiled_model_sha256','case_id','timestep',
                           'engine_version','actuator_modes' if mobile else 'controller_configuration'))
    start_error=float(np.max(abs(states[0]-states[1])))
    if not np.isfinite(start_error) or start_error>2e-5:
        raise ValueError('Different initial poses')
    stats.update(intervals=CASES[case],max_initial_pose_difference=start_error,
                 restricted_cito_indices=[row['index'] for row in plans[0]['intervals']
                                          if row['structure']['formulation']=='restricted_cito'],
                 relative_objective_percent=100*(stats['ci-ddp']['objective']/stats['ipopt']['objective']-1),
                 cpu_ratio_ddp_over_ipopt=stats['ci-ddp']['repeat_cpu_s']/stats['ipopt']['repeat_cpu_s'])
    return stats


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,default=Path('outputs/sequences'))
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--cases',choices=CASES,nargs='+',default=list(CASES))
    cli.add_argument('--compact',action='store_true',
                     help='Audit complete paired compact Panda runs without timing repeats')
    args=cli.parse_args()
    if args.compact:
        if any(c in ('rby','mix') for c in args.cases):
            cli.error('Use --cases panel box assembly with --compact')
        report={case:audit_compact(args.root,case) for case in args.cases}
        write_json(args.output/'summary.json',report)
        for case,data in report.items():
            print(case,*[(m,data[m]['total_cpu_s'],data[m]['passed']) for m in METHODS])
        raise SystemExit(0)
    report={case:audit(args.root,case,args.output) for case in args.cases}
    write_json(args.output/'summary.json',report)
    for case,data in report.items():
        print(case,*[(m,round(data[m]['repeat_cpu_s'],3),data[m]['objective'],data[m]['execution_passed'])
                     for m in METHODS])
