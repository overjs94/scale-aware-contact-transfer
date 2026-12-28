"""Execute an entire fresh three-arm handover without prescribing either free body."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from contact_transfer.contact_simulation import MujocoContactScene
from contact_transfer.perturbations import WrenchSchedule
from contact_transfer.full_recording import write_json,load_interval
from contact_transfer.full_validation import validate_interval
from contact_transfer.mobile_panel import (MobileController,MobilePlan,build_scene,planned_collisions,
                                           allowed_pair,object_reference)
from contact_transfer.trajectory import interval_structure
from contact_transfer.transfer_lift import (check_lift_pmi, lift_dwell, setup, lift_contacts,
                                            lift_keys, LiftAdmittance, GuardedLiftAdmittance, measured_envelopes)


def assemble(p,folder,report):
    case=p.case
    if not report['planned'] or [x['index'] for x in report['intervals']]!=[0,1,2]:
        raise ValueError('Partial handover')
    sys=p.system
    if ('joint_target' in p.config)!=('target_realization' in report):
        raise ValueError('Target record and planning policy disagree')
    keys=lift_keys(p,target_record=report.get('target_realization'))
    if 'joint_target' in p.config and p.source!=report['source']:
        raise ValueError('Mismatched transfer or realized anchors')
    times=[0.]
    Q,V,L=[],[],[]
    for k,row in enumerate(report['intervals']):
        r=load_interval(folder/f'interval{k}.npz',row['initial_sha256'])
        cs=lift_contacts(p,k,len(r.dt))
        dwell=False
        if report.get('strict') or report.get('configuration_update') or r.configuration_update != 'contact_coordinate_midpoint':
            dwell = lift_dwell(keys[k], keys[k+1], cs, len(r.dt))
            check_lift_pmi(report, row, r, dwell)
            if (not row['passed'] or row['primal'] != r.primal_residual
                    or not row['independent']['passed']
                    or row['structure'] != interval_structure(cs, len(r.dt))
                    or row['structure'] != r.continuation['structure']):
                raise ValueError('Unverified handover contact schedule')
        if (not validate_interval(p,r,cs,audit_work=report.get('strict',False))['passed'] or r.objective!=row['objective']
                or r.continuation['interval_backend']!=report['backend']
                or (not dwell and r.continuation.get('chart_reconstruction_limit')!=p.config['chart_reconstruction_limit_rad'])
                or len(r.dt)!=p.config['steps'][k]
                or np.max(abs(r.q[[0,-1]]-keys[k:k+2]))>2e-5):
            raise ValueError('Mismatched or invalid handover interval')
        for j,(q,v) in enumerate(zip(r.q,r.v)):
            if j==len(r.dt) and k<2:
                break
            joint=case.ready.copy()
            vel=np.zeros_like(joint)
            for i,idx in enumerate(p.indices):
                joint[idx]=q[sys.q_slices[i]]
                vel[idx]=v[sys.v_slices[i]]
            Q.append(np.r_[joint,q[sys.q_slices[2]]])
            V.append(np.r_[vel,v[sys.v_slices[2]]])
            if j==len(r.dt):
                L.append(L[-1])
                break
            times.append(times[-1]+r.dt[j])
            w=[]
            for c in cs:
                R=case.panel.fk(q[sys.object_q],'panel')[:3,:3]@c.basis()
                z=r.impulses[c.name][j]/r.dt[j]
                w.append(np.r_[R@z[:3] if len(z)==6 else np.zeros(3),R@z[-3:]])
            L.append(w)
    if not np.isclose(times[-1],case.data['base_start']):
        raise ValueError('Handover must end at departure')
    return MobilePlan(case,np.array(times),np.array(Q),np.array(V),None,np.array(L),
                      None,max(x['primal'] for x in report['intervals']),p.source,{})


def execution_plan_id(plan):
    return hashlib.sha256(plan.q.tobytes()+plan.v.tobytes()+plan.reactions.tobytes()).hexdigest()


def assess(p,trace):
    case=p.case
    flags=np.zeros((len(trace.time),4),bool)
    unexpected={}
    for t,pair,gap,w in zip(trace.contact_time,trace.contact_pair,trace.contact_gap,trace.contact_wrench):
        if gap<-.002 and not allowed_pair(pair):
            unexpected['/'.join(pair)]=min(unexpected.get('/'.join(pair),0.),float(gap))
        if 'panel_collision_0' not in pair or np.linalg.norm(w[3:])<.001:
            continue
        for i,needle in enumerate(('rby_pad_negative','rby_pad_positive','rby_contact_left_collision_','panda_tool_collision_')):
            if any(name.startswith(needle) for name in pair):
                flags[round(t/trace.metadata['timestep']),i]=True
    errors=[]
    for key in case.data['keyframes'][:4]:
        pose=trace.object_pose[np.argmin(abs(trace.time-key['time'])),0]
        desired=object_reference(case,key['time'])[0]
        errors.append([float(np.linalg.norm(pose[:3]-desired[:3])),
                       float((Rotation.from_quat(desired[3:]).inv()*Rotation.from_quat(pose[3:])).magnitude())])
    active=(trace.time>=2)&(trace.time<case.data['fixed_release'])
    carried=trace.time>=case.data['fixed_release']
    retention=flags[active].mean(axis=0)
    handover=flags[carried,:3].mean(axis=0)
    released=not flags[trace.time>=trace.time[-1]-.25,3].any()
    margin=np.r_[case.rby.effort,case.panda.effort]-np.max(abs(trace.torque),axis=0)
    tilt=Rotation.from_quat(trace.object_pose[:,1,3:]).as_euler('xyz')[:,:2]
    passed=(np.all(np.array(errors)<[.015,.08]) and not unexpected and np.min(retention)>.95
            and np.min(handover)>.95 and released and margin.min()>=-1e-6 and np.max(abs(tilt))<.08)
    return dict(execution_passed=bool(passed),keyframe_errors_m_rad=errors,
                loaded_contact_fractions=retention,after_handover_fractions=handover,
                fixed_support_released=released,unexpected_penetrations_m=unexpected,
                min_effort_margin=margin.min(),support_peak_Nm=np.max(abs(trace.torque[:,case.rby.n:]),axis=0),
                base_tilt_rad=np.max(abs(tilt)),duration_s=float(trace.time[-1]),
                initial_pose_sha256=hashlib.sha256(np.r_[trace.q[0],trace.object_pose[0].ravel()].astype('<f8').tobytes()).hexdigest(),
                **{k: trace.metadata[k] for k in ('engine_version','scene_sha256','compiled_model_sha256',
                          'case_id','plan_id','timestep','actuator_modes','attachments')})


def joint_check(p, trace):
    """Check every measured effort including closure, departure and both wheels."""
    limits = np.r_[p.case.rby.effort,p.case.panda.effort]
    from contact_transfer.servo_reserve import check_effort
    return check_effort(limits,trace)


def run(folder,out,config,control='feedforward',match_point_mu=False,*,admittance_time_constant_s=None,
        disturbances=(), initial_translation_offsets=None, guard=None, plant=None, allocation_kernel=None):
    if guard is not None and control != 'admittance':
        raise ValueError('The servo reserve requires admittance control')
    if admittance_time_constant_s is not None and (
            control != 'admittance' or not np.isfinite(admittance_time_constant_s)
            or admittance_time_constant_s <= 0):
        raise ValueError('A positive finite time constant requires admittance control')
    out.mkdir(parents=True,exist_ok=False)
    report=json.loads((folder/'planning.json').read_text())
    if report.get('config',config)!=config:
        raise ValueError('Changed control or lift settings')
    support={'Panda':'panda',config['rb5']['model']:'rb5'}[report['support']]
    p=setup(out,support,config)
    case=p.case
    if config.get('shared_tool') and report.get('support_tools') != [
            case.data[k] for k in ('mobile_support_tool','external_support_tool')]:
        raise ValueError('Changed mobile or external support URDF')
    plan=assemble(p,folder,report)
    if match_point_mu:
        case.data['native_point_mu']=case.data['optimization']['point_mu']
    if plant is not None:
        if (not match_point_mu or set(plant) != {'point_mu','density_scale'}
                or not np.isfinite(plant['point_mu']) or plant['point_mu']<=0):
            raise ValueError('Expected point friction and panel density for matched-material replay')
        case.data['native_point_mu']=plant['point_mu']
    build_scene(case,out/'scene.xml',panel_density_scale=1. if plant is None else plant['density_scale'])
    names=['rby_'+n for n in case.rby.joint_names]+['panda_'+n for n in case.panda.joint_names]
    motors=['rby_motor_'+n for n in case.rby.joint_names]+['panda_motor_'+n for n in case.panda.joint_names]
    modes=['torque' if 'wheel' in n else 'position' for n in case.rby.joint_names]
    modes+=[case.data.get('fixed_support',{}).get('control','torque')]*case.panda.n
    scene=MujocoContactScene(out/'scene.xml',names,motors,['panel','rby_urdf_base'],actuator_modes=modes)
    options = {} if admittance_time_constant_s is None else dict(time_constant_s=admittance_time_constant_s)
    if allocation_kernel is not None:
        if guard is None or allocation_kernel not in ("numpy","eigen"):
            raise ValueError("Expected a guarded position controller and a supported allocator")
        from contact_transfer.lift_allocation import AllocatedLiftAdmittance
        controller = AllocatedLiftAdmittance(plan,scene,problem=p,kernel=allocation_kernel,guard=guard,**options)
    elif guard is not None:
        controller = GuardedLiftAdmittance(plan, scene, guard=guard, **options)
    else:
        controller={'feedforward':MobileController,'admittance':LiftAdmittance}[control](plan,scene,**options)
    if scene.model.neq or any(scene.model.body_mocapid[b]>=0 for b in scene.objects):
        raise ValueError('Expected independent passive panel and mobile base')
    bad=planned_collisions(plan,scene)
    if bad:
        write_json(out/'failure.json',dict(planned_penetrations=bad))
        raise RuntimeError(f'Planned collision: {bad}')
    schedule = WrenchSchedule(disturbances)
    if any(pulse.body != 'panel' or pulse.start+pulse.duration > plan.times[-1] for pulse in schedule.pulses):
        raise ValueError('Handover disturbances must fit inside the run and act on the panel')
    trace=scene.run(controller,controller.reference,plan.times[-1],
        initial_translation_offsets=initial_translation_offsets,
        external_forces=schedule if schedule.pulses else None,
        case_id=hashlib.sha256(json.dumps(case.data,sort_keys=True).encode()).hexdigest(),
        plan_id=execution_plan_id(plan),
        initial_q=controller.reference(0)[0],progress=lambda t,d:print(t,d,flush=True))
    if guard is not None:
        trace.metadata.update(guard=guard,servo_reserve=controller.servo.summary())
    if schedule.pulses:
        trace.metadata['external_disturbances'] = schedule.to_list()
    trace.metadata.update(mobile_base_pose_prescribed=False,object_pose_prescribed=False,lift_control=control)
    if control=='admittance':
        trace.metadata['admittance_time_constant_s']=controller.time_constant_s
    if config.get('shared_tool'):
        trace.metadata['support_tools']=report['support_tools']
    if plant is not None:
        trace.metadata['plant'] = dict(plant)
    if allocation_kernel is not None:
        write_json(out/'allocation.json',controller.logs)
        trace.metadata['online_allocation']=dict(kernel=allocation_kernel,period_s=.01,observer_s=.03,
            attempts=len(controller.logs),accepted=sum(r['accepted'] for r in controller.logs),
            log_sha256=hashlib.sha256((out/'allocation.json').read_bytes()).hexdigest())
    trace.save(out/'execution.npz')
    result=assess(p,trace)
    if control=='admittance':
        result['admittance_time_constant_s']=controller.time_constant_s
    physical=case.data
    if plant is not None:
        result['plant']=dict(plant)
        physical=dict(physical,optimization=dict(physical['optimization'],point_mu=plant['point_mu']))
    checks=measured_envelopes(physical,p.source,trace)
    result.update(control=control,envelopes=checks,tracking_contact_passed=result['execution_passed'],
                  native_point_mu=case.data.get('native_point_mu',.9))
    result['execution_passed']=result['tracking_contact_passed'] and all(v['passed'] for v in checks.values())
    for key in ('initial_translation_offsets_world_m', 'external_disturbances', 'guard', 'servo_reserve','online_allocation'):
        if key in trace.metadata:
            result[key] = trace.metadata[key]
    if guard is not None:
        result['joint_check'] = joint_check(p,trace)
        result['execution_passed'] &= result['joint_check']['passed']
    write_json(out/'result.json',result)
    print(result['execution_passed'],result['keyframe_errors_m_rad'],checks)
    return result['execution_passed']


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--input',type=Path,required=True)
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--config',type=Path,default=Path('configs/transfer-lift.json'))
    cli.add_argument('--control',choices=('feedforward','admittance'),default='feedforward')
    cli.add_argument('--servo-guard',type=Path,
                     help='JSON with servo fractions and support normal preload')
    cli.add_argument('--shared-tool',action='store_true')
    cli.add_argument('--admittance-time-constant-s',type=float,
                     help='Shared point admittance time constant in seconds (default 0.4)')
    cli.add_argument('--match-point-mu',action='store_true',
                     help='Material sensitivity only, use planner friction at both point contacts')
    args=cli.parse_args()
    config=json.loads(args.config.read_text())
    if args.shared_tool:
        config['shared_tool']=True
    ok=run(args.input,args.output,config,args.control,args.match_point_mu,
           admittance_time_constant_s=args.admittance_time_constant_s,
           guard=json.loads(args.servo_guard.read_text()) if args.servo_guard else None)
    raise SystemExit(0 if ok else 1)
