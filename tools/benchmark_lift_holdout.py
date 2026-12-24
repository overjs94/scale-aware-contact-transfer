"""Paired closed-loop generalization checks with immutable lift plans."""
import argparse
from pathlib import Path

import numpy as np

from benchmark_lift_margin import METHODS, MODES, STUDY, read_json, execute, dispatch
from contact_transfer.perturbations import WrenchPulse

ROOT = Path('docs/validation/pmi-heldout')
PLANS = STUDY.parent/'plans'


def scenarios(spec):
    peak = spec['pulse_peak_N']
    if not np.isfinite(peak) or peak<=0:
        raise ValueError('Expected a positive pulse peak')
    cases = {'baseline': {}}
    for label, s in spec['pulses'].items():
        d = np.asarray(s['direction'],float)
        if (label in cases or d.shape!=(3,) or not np.isfinite(d).all() or not np.linalg.norm(d)
                or not 2. <= s['start_s'] < s['start_s']+s['duration_s'] <= 6.):
            raise ValueError('Invalid pulse direction or timing')
        pulse = WrenchPulse('panel',s['start_s'],s['duration_s'],tuple(peak*d/np.linalg.norm(d)))
        cases[label] = dict(disturbances=[pulse])
    return cases


def jobs(root,spec,plans=PLANS,modes=MODES):
    cases = scenarios(spec)
    for plant,values in spec['plants'].items():
        for label,opts in cases.items():
            for mode in modes:
                for method in METHODS:
                    folder = plans/mode/f'rb5-{method}'
                    out = root/plant/mode/method/label
                    yield folder, out, dict(opts,plant=values), spec['control']


def solve_reserved(job):
    """Re-solve from the common geometric seed. No trajectory from the holdout is used."""
    import casadi as ca
    from contact_transfer.transfer_lift import setup, optimize_lift
    output,mode,method = job
    folder = output/mode/f'rb5-{method}'
    folder.mkdir(parents=True,exist_ok=False)
    cfg = dict(read_json(PLANS/mode/f'rb5-{method}'/'planning.json')['config'],
               tracking_reserve=read_json(ROOT/'reserve.json'))
    old = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        problem = setup(folder,'rb5',cfg)
        report = optimize_lift(problem,method,folder,strict_pmi=True)
    finally:
        ca.GlobalOptions.setMaxNumDir(old)
    return report['planned']


def static_headroom(problem, fraction, force_floor, *, posture=None):
    """Independent gravity and point-cone feasibility at the initial fixed dwell."""
    from contact_transfer.full_validation import numeric_contact
    from contact_transfer.generalized_conic import fixed_generalized_margin
    from contact_transfer.system import reserved_effort
    from contact_transfer.transfer_lift import lift_contacts,lift_keys
    from contact_transfer.generalized_conic import SupportedPoint
    from copy import copy
    p=copy(problem)
    p.config=dict(p.config, tracking_reserve=dict(p.config['tracking_reserve'],point_min_N=force_floor))
    q=lift_keys(p)[0] if posture is None else posture
    sys=p.system
    maps,tmaps,caps=[],[],[]
    for c in lift_contacts(p,0,p.config['steps'][0]):
        J=numeric_contact(p,c,q)[1]
        point=c.capability.kind=='P'
        X=np.c_[np.zeros((sys.nv,3)),J.T] if point else J.T
        maps.append(-X[sys.object_v])
        tmaps.append(np.asarray(sys.B).T@X)
        caps.append(SupportedPoint(c) if point else c.capability)
    gravity=np.concatenate([r.gravity(q[s]) for r,s in zip(p.robots,sys.q_slices)])
    result=fixed_generalized_margin(maps,p.task_load(q[sys.object_q]),caps,
        torque_gravity=gravity,torque_maps=tmaps,effort=reserved_effort(sys.effort,fraction),fixed_rho=0.)
    return dict(fraction=fraction,force_floor_N=force_floor,feasible=result['certificate'],
                status=result['status'],residual=result['primal_residual'] if result['certificate'] else None)


def screen(out):
    """Compare a full-vertex nominal SOCP sweep to the cheaper dwell check."""
    from tempfile import TemporaryDirectory
    from contact_transfer.full_recording import write_json
    from contact_transfer.transfer_lift import setup, lift_keys, optimize_lift, lift_contacts, dwell_feasibility
    reserve=read_json(ROOT/'reserve.json')
    records={}
    for mode in MODES:
        cfg=read_json(PLANS/mode/'rb5-ipopt/planning.json')['config']
        with TemporaryDirectory() as tmp:
            problem=setup(Path(tmp),'rb5',dict(cfg,tracking_reserve=reserve,precheck_dwell=True))
            q=lift_keys(problem)[0]
            records[mode]=[static_headroom(problem,fraction,floor,posture=q)
                for floor in (2.,4.) for fraction in (0.,.02,.05,.10,.15)]
            cells=lift_contacts(problem,0,cfg['steps'][0])
            verdict=dwell_feasibility(problem,q,cells)
            matching=next(r for r in records[mode] if r['fraction']==reserve['effort_fraction']
                          and r['force_floor_N']==reserve['point_min_N'])
            if verdict['status']!=matching['status']:
                raise ValueError('Reduced and full static conic checks disagree')
            if verdict['status']=='PrimalInfeasible':
                for method in METHODS:
                    d=out/mode/method
                    d.mkdir(parents=True,exist_ok=False)
                    r=optimize_lift(problem,method,d,strict_pmi=True)
                    if r.get('stopped_at_infeasible_dwell')!=0:
                        raise ValueError('Infeasible fixed dwell was not rejected')
    write_json(out/'static.json',records)


def load_plan(folder):
    from tempfile import TemporaryDirectory
    from contact_transfer.transfer_lift import setup
    from replay_lift import assemble
    plan=read_json(folder/'planning.json')
    with TemporaryDirectory() as tmp:
        problem=setup(Path(tmp),'rb5',plan['config'])
        if problem.source != plan['source']:
            raise ValueError('Source refinement changed')
        mobile=assemble(problem,folder,plan)
    return problem,mobile


def certify(folder,problem,spec):
    """Re-evaluate frozen inverse dynamics at actual density and friction."""
    from copy import copy
    from benchmark_pmi_handover import frozen_reserve
    from contact_transfer.full_recording import load_interval
    from contact_transfer.transfer_lift import lift_contacts
    from contact_transfer.system import planning_effort
    plan=read_json(folder/'planning.json')
    physical=problem.system.effort
    worst=0.
    min_force=np.inf
    for k,row in enumerate(plan['intervals']):
        r=load_interval(folder/f'interval{k}.npz',row['initial_sha256'])
        worst=max(worst,float(np.max(np.abs(r.tau)/physical)))
        if np.any(np.abs(r.tau)>planning_effort(problem.system)+1.e-6):
            raise ValueError('Torque reserve violated')
        for c in lift_contacts(problem,k,len(r.dt)):
            if c.maintained_steps:
                forces=r.impulses[c.name][:,2]/r.dt
                minimum=float(np.min(forces[list(c.maintained_steps)]))
                if minimum<c.maintained_normal_min_N-1.e-6:
                    raise ValueError('Planned normal load below its configured floor')
                min_force=min(min_force,minimum)
        if k==1:
            lift=r
    records={}
    for name,plant in spec['plants'].items():
        p=copy(problem)
        p.case=copy(problem.case)
        d=problem.case.data
        p.case.data=dict(d,optimization=dict(d['optimization'],point_mu=plant['point_mu']))
        contacts=lift_contacts(p,1,len(lift.dt))
        cells=[frozen_reserve(p,lift,contacts,k,density_scale=plant['density_scale'])
               for k in range(len(lift.dt))]
        bound=np.min([c['rho']*np.array(c['scale'][3:]) for c in cells],axis=0)
        if not np.all(np.isfinite(bound)) or min(bound)<=0:
            raise ValueError('Invalid directional bound')
        for opts in scenarios(spec).values():
            for pulse in opts.get('disturbances',[]):
                if np.any(np.abs(pulse.force_world_N)>=bound):
                    raise ValueError('Disturbance not strictly inside the certified force box')
        records[name]=dict(bound_N=bound.tolist(),cells=cells)
    return dict(planned_peak_ratio=worst,planned_min_normal_N=min_force,
                objective=plan['objective'],cpu_s=plan['total_cpu_s'],capacity=records)


def audit_run(folder,output,options,control,cache,spec):
    """Audit a closed-loop run and its matched pre-pulse state."""
    from benchmark_lift_margin import audit_trial
    from lift_contact_windows import measure
    from report_sequences import digest
    import xml.etree.ElementTree as ET
    if folder not in cache:
        cache[folder]=load_plan(folder)
    p,mobile=cache[folder]
    plant=options['plant']
    scene=output/'scene.xml'
    document=ET.parse(scene)
    inertia=document.find(".//body[@name='panel']/inertial")
    link=p.case.panel.tree.links['panel']
    target=link.inertia*plant['density_scale']
    np.testing.assert_allclose(float(inertia.get('mass')),link.mass*plant['density_scale'],rtol=1e-11)
    np.testing.assert_allclose(np.fromstring(inertia.get('fullinertia'),sep=' '),
        target[[0,1,2,0,0,1],[0,1,2,1,2,2]],rtol=1.e-10,atol=1.e-13)
    pairs={pair.get('geom1'):pair for pair in document.findall('.//pair')
           if pair.get('geom2')=='panel_collision_0'}
    for key in ('panda_tool_collision_0','rby_contact_left_collision_0'):
        if list(map(float,pairs[key].get('friction').split()[:2]))!=[plant['point_mu']]*2:
            raise ValueError('Mismatched point friction')
    if read_json(output/'result.json')['scene_sha256']!=digest(scene):
        raise ValueError('Scene changed after rollout')
    extra={}
    score=audit_trial(p,mobile,output,options,control,diagnostics=extra)
    windows={}
    for key,pulse in spec['pulses'].items():
        if output.name not in ('baseline',key):
            continue
        r=measure(output/'execution.npz',pulse)
        w=r['windows']
        counts=sum((np.asarray(w[k]['missed']) for k in ('pre','pulse','post')))
        if counts.tolist()+w['handover']['missed']!=score['missed_by_contact']:
            raise ValueError('Contact window counts disagree with rollout')
        windows[key]=dict(prefix=r['prefix_sha256'],missed=[w[k]['ticks'] for k in
                                                         ('pre','pulse','post','handover')])
    return dict(**score,**extra,windows=windows)


def support_geometry(run,record,models):
    """Count geometric separation separately from unloaded soft contact."""
    import mujoco as mj
    from lift_support_gap import support_history
    from report_sequences import digest
    path=run/'execution.npz'
    result=read_json(record/'result.json')
    metrics=read_json(record/'audit.json')
    if digest(run/'scene.xml')!=result['scene_sha256'] or digest(path)!=metrics['trace_sha256']:
        raise ValueError('Different kinematics or scene')
    key=metrics['model']
    if key not in models:
        models[key]=mj.MjModel.from_xml_path(str(run/'scene.xml'))
    gaps,loaded,err=support_history(models[key],path)
    missing=int((~loaded).sum())
    if missing!=metrics['missed_by_contact'][3]:
        raise ValueError('Load count differs from the trace audit')
    return dict(trace_sha256=metrics['trace_sha256'],missing=missing,separated=int((gaps>0.).sum()),
                unloaded_touch=int((~loaded & (gaps<=0.)).sum()),peak_gap_m=float(gaps.max()),
                max_contact_distance_error_m=err)


def matrix(stage, spec):
    if stage=='trials':
        return spec,MODES
    if stage=='reserved':
        subset={label:spec['plants'][label] for label in ('reference','both')}
        return dict(spec,plants=subset),('on',)
    raise ValueError('Unknown comparison')


def verified_rows(directory,stage,spec):
    """One result per prescribed case. Missing runs must never change denominators."""
    import json
    from report_sequences import same,digest
    spec,modes=matrix(stage,spec)
    original=read_json(STUDY.parent/'floor10/summary.json')
    if spec['control']!=original['protocol']['control']:
        raise ValueError('Not the frozen 10 N controller')
    models,identities={},{}
    poses={}
    rows=[]
    for _,path,opts,ctrl in jobs(directory/stage,spec,modes=modes):
        plant,mode,method,label=path.parts[-4:]
        r=read_json(path/'audit.json')
        data=read_json(path/'result.json')
        geometry=read_json(path/'geometry.json')
        if (geometry['trace_sha256']!=r['trace_sha256']
                or geometry['missing']!=r['missed_by_contact'][3]
                or geometry['missing']!=geometry['separated']+geometry['unloaded_touch']
                or not 0<=geometry['max_contact_distance_error_m']<1.e-9):
            raise ValueError('Inconsistent geometric separation')

        same(ctrl,data,ctrl.keys())
        prior=original['ablation'][mode][method]['nominal']
        servo=data['servo_reserve']
        fractions=data['loaded_contact_fractions']+data['after_handover_fractions']
        gaps=[round((1.-v)*n) for v,n in zip(fractions,[4000]*4+[2001]*3,strict=True)]
        if (gaps!=r['missed_by_contact'] or min(fractions)!=r['minimum_retention']
                or data['keyframe_errors_m_rad'][-1][0]!=r['final_error_m']
                or r['shaped_servo_samples']!=sum(servo['affected_samples'])
                or r['peak_requested_ratio']!=max(servo['peak_requested_ratio'])
                or r['point_ticks']!=4000 or r['point_minima_N'][1]!=r['min_external_normal_N']
                or not 0<=r['below_2N_ticks']<=r['below_4N_ticks']<=r['point_ticks']
                or abs(max(0.,r['peak_moment_Nm']-1.)-
                       data['envelopes']['edge_grip']['peak_moment_violation_Nm'])>1.e-10):
            raise ValueError(f'Inconsistent trace metrics at {path}')
        same(r,poses.setdefault(mode,r),('initial_pose',))
        if (digest(path/'result.json')!=r['result_sha256']
                or data['duration_s']!=8. or data['control']!='admittance'
                or data['execution_passed']!=r['execution_passed']
                or data['joint_check']['max_ratio']!=r['max_effort_ratio']
                or sum(data['joint_check']['saturated_samples'])!=r['saturated_samples']
                or data['plant']!=opts['plant'] or data['native_point_mu']!=opts['plant']['point_mu']
                or data['initial_pose_sha256']!=r['initial_pose']
                or data['compiled_model_sha256']!=r['model'] or data['plan_id']!=r['plan_id']
                or data['timestep']!=.001 or data['attachments'] or data['engine_version']!='4.0.0'
                or r['continuous_passed']!=(r['execution_passed'] and not any(r['missed_by_contact']))):
            raise ValueError(f'Mismatched result at {path}')
        expected=json.loads(json.dumps([p.to_dict() for p in opts.get('disturbances',())]))
        if data.get('external_disturbances',[])!=expected:
            raise ValueError('Disturbance mismatch')
        same(r,prior,('initial_pose',))
        if stage=='trials':
            same(r,prior,('plan_id',))
        same(r,identities.setdefault((mode,method),r),('plan_id','initial_pose'))
        if plant=='reference':
            same(r,prior,('model',))
        if models.setdefault(plant,r['model'])!=r['model']:
            raise ValueError('Plant changed across treatments')
        if stage=='reserved':
            same(r,read_json(directory/'trials'/plant/mode/method/label/'audit.json'),
                 ('model','initial_pose'))
        base=read_json(path.parent/'baseline/audit.json')
        for k,w in r['windows'].items():
            if not max(gaps)<=sum(w['missed'])<=sum(gaps):
                raise ValueError('Impossible missing tick counts')
            if w['prefix']!=base['windows'][k]['prefix']:
                raise ValueError('History changed before the pulse')
        if set(r['windows'])!=(set(spec['pulses']) if label=='baseline' else {label}):
            raise ValueError('Missing time window')
        if r['execution_passed'] and (r['saturated_samples'] or not data['tracking_contact_passed']
                or not all(x['passed'] for x in data['envelopes'].values())):
            raise ValueError('False physical pass')
        windows=next(iter(r['windows'].values()))['missed']
        rows.append(dict(stage=stage,plant=plant,source_margin=mode,solver=method,condition=label,
                         **{k:r[k] for k in ('execution_passed','continuous_passed','saturated_samples',
                            'max_effort_ratio','peak_requested_ratio','shaped_servo_samples',
                            'peak_moment_Nm','min_external_normal_N','below_2N_ticks','below_4N_ticks',
                            'final_error_m','trace_sha256')},
                         peak_moment_time_s=r['peak_moment_time_s'],
                         minimum_retention=r['minimum_retention'],
                         strict_moment_passed=r['execution_passed'] and r['peak_moment_Nm']<=1.,
                         separated_ticks=geometry['separated'],unloaded_touch_ticks=geometry['unloaded_touch'],
                         peak_gap_m=geometry['peak_gap_m'],missed_total=sum(windows),
                         missed_during=windows[1] if label!='baseline' else None,
                         unforced_same_window=base['windows'][label]['missed'][1] if label!='baseline' else None))
    if len(set(models.values()))!=len(spec['plants']):
        raise ValueError('Multiple plants produced the same compiled model')
    return rows


def summarize(rows):
    out={}
    for row in rows:
        group='baseline' if row['condition']=='baseline' else 'loaded'
        d=out.setdefault(group,{}).setdefault(row['source_margin'],{}).setdefault(row['solver'],{})
        for key,inc in [('runs',1),('passed',row['execution_passed']),('continuous',row['continuous_passed']),
                        ('no_moment_slack',row['strict_moment_passed']),('saturated',row['saturated_samples']),
                        ('below_2N_ticks',row['below_2N_ticks']), ('below_4N_ticks',row['below_4N_ticks']),
                        ('shaped_servo_samples',row['shaped_servo_samples']),
                        ('separated_ticks',row['separated_ticks']),('unloaded_touch_ticks',row['unloaded_touch_ticks']),
                        ('missed_pulse_ticks',row['missed_during'] or 0),
                        ('missed_baseline_ticks',row['unforced_same_window'] or 0)]:
            d[key]=d.get(key,0)+int(inc)
        for key in ('max_effort_ratio','peak_moment_Nm','peak_requested_ratio','final_error_m'):
            d[key]=max(d.get(key,0.),row[key])
        for key in ('min_external_normal_N',):
            d[key]=min(d.get(key,np.inf),row[key])
    return out


def paired_reserve(before, after):
    """Compare planning constraints only on common feasible treatments."""
    keys=('plant','source_margin','solver','condition')
    def indexed(rows):
        index={tuple(r[k] for k in keys):r for r in rows}
        if len(index)!=len(rows):
            raise ValueError('Duplicate trial')
        return index
    new=indexed(after)
    previous=indexed(before)
    if not new or not new.keys()<=previous.keys():
        raise ValueError('Unmatched reserve replays')
    def totals(rows):
        return dict(
            runs=len(rows),passed=sum(r['execution_passed'] for r in rows),
            continuous=sum(r['continuous_passed'] for r in rows),
            saturated_samples=sum(r['saturated_samples'] for r in rows),
            min_external_normal_N=min(r['min_external_normal_N'] for r in rows),
            below_2N_ticks=sum(r['below_2N_ticks'] for r in rows),
            below_4N_ticks=sum(r['below_4N_ticks'] for r in rows),
            measured_ticks=4000*len(rows),shaped_servo_samples=sum(r['shaped_servo_samples'] for r in rows),
            peak_requested_ratio=max(r['peak_requested_ratio'] for r in rows),
            max_effort_ratio=max(r['max_effort_ratio'] for r in rows),
            peak_moment_Nm=max(r['peak_moment_Nm'] for r in rows),
            max_final_error_m=max(r['final_error_m'] for r in rows))
    return dict(original=totals([previous[k] for k in new]),reserved=totals(after))


def write_tables(directory,stage,spec):
    import csv
    from contact_transfer.full_recording import write_json
    rows=verified_rows(directory,stage,spec)
    folder=directory/stage
    if stage=='reserved':
        before=verified_rows(directory,'trials',spec)
        write_json(folder/'paired.json',paired_reserve(before,rows))
    write_json(folder/'summary.json',summarize(rows))
    with (folder/'outcomes.csv').open('w',newline='') as file:
        table=csv.DictWriter(file,fieldnames=rows[0],lineterminator='\n')
        table.writeheader()
        table.writerows(rows)


def main():
    from contact_transfer.full_recording import write_json
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--stage',choices=('trials','screen','plan','reserved'),required=True)
    parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--audit-only',action='store_true')
    args=parser.parse_args()
    if args.workers < 1 or (args.audit_only and args.stage in ('plan','screen')):
        parser.error('Use positive worker count and audit only complete replays')
    out=args.output
    if args.stage=='screen':
        screen(out/'preflight')
        return
    if args.stage=='reserved':
        if not (out/'trials/summary.json').is_file():
            parser.error('The matched trials must be audited before the reserved replays')
        for mode in MODES:
            for method in METHODS:
                report=read_json(out/'plans'/mode/f'rb5-{method}'/'planning.json')
                if report['planned']!=(mode=='on'):
                    raise ValueError('Eligibility changed. Review the paired protocol before executing.')
    if args.stage=='plan':
        queue=[(out/'plans',m,s) for m in MODES for s in METHODS]
        for task,ok in zip(queue,dispatch(solve_reserved,queue,args.workers)):
            print(task[1:], 'planned' if ok else 'failed, excluded from physical execution')
        return
    protocol=read_json(ROOT/'protocol.json')
    spec,modes=matrix(args.stage,protocol)
    folder=out/args.stage
    plans=PLANS if args.stage=='trials' else out/'plans'
    cache={}
    for mode in modes:
        for method in METHODS:
            f=plans/mode/f'rb5-{method}'
            p,mobile=cache[f]=load_plan(f)
            certificate=certify(f,p,protocol)
            write_json(folder/'certificates'/mode/(method+'.json'),certificate)
    tasks=list(jobs(folder,spec,plans,modes))
    if not args.audit_only:
        dispatch(execute,tasks,args.workers)
    models={}
    for f,path,kw,ctrl in tasks:
        write_json(path/'audit.json',audit_run(f,path,kw,ctrl,cache,spec))
        write_json(path/'geometry.json',support_geometry(path,path,models))
    write_tables(out,args.stage,protocol)


if __name__=='__main__':
    main()
