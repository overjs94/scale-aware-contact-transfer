"""Verify and execute complete sequences or explicitly marked interval substitutions."""
import argparse
from contact_transfer.configuration import TORQUE_INTEGRATIONS
import time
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
from benchmark_sequence import DEFAULT_ROOT, strict_status
from export_full_recording import load_recorded_plan
from contact_transfer.discretization import resting_update


def check_predictor(plan, row, result):
    """The first phase produces only an internal primal/dual initial guess."""
    cap = result.continuation.get('ipopt_predictor_iterations')
    phase = row.get('ipopt_predictor')
    if cap is None and phase is None:
        if 'predictor_transfer' in row:
            raise ValueError('Unverified IPOPT predictor transfer')
        return
    steps = result.continuation['motion_iterations']
    kkt = row.get('kkt', {})
    hybrid = plan['backend'] == 'ci-ddp-merit'
    if (not plan.get('strict') or plan['backend'] not in ('ipopt', 'ci-ddp-merit') or not phase
            or (hybrid and (row.get('predictor_transfer') != 'primal_dual' or not steps or steps[-1] <= 0))
            or (not hybrid and 'predictor_transfer' in row)
            or type(cap) is not int or not 0 < cap < row['max_iterations']
            or phase.get('limit') != cap or row.get('small_barrier') or 'seed_file_sha256' in row
            or len(steps) != 2 or any(type(n) is not int or n < 0 for n in steps)
            or sum(steps) > row['max_iterations']
            or row.get('iterations', steps) != steps
            or phase.get('iterations') != steps[0] or not 0 <= steps[0] <= cap
            or phase.get('status') not in ('Solve_Succeeded','Maximum_Iterations_Exceeded')
            or (phase['status'] == 'Maximum_Iterations_Exceeded' and steps[0] != cap)
            or not 0 <= phase.get('cpu_s', -1) <= row['solver_cpu_s']
            or set(kkt) != {'primal','stationarity','dual_sign','complementarity'}
            or any(not 0 <= v <= plan['tolerance'] for v in kkt.values())
            or kkt['primal'] != result.primal_residual):
        raise ValueError('Unverified IPOPT predictor or final KKT residuals')


def check_restoration(plan, row, result):
    """A feasibility projection alone cannot qualify as a motion solve."""
    report = row.get('arm_restoration')
    flag = result.continuation.get('arm_restoration')
    if report is None and flag is None:
        if 'restoration_profile' in row or 'restoration_profile' in result.continuation:
            raise ValueError('Missing arm restoration')
        return
    steps = result.continuation['motion_iterations']
    kkt = row.get('kkt', {})
    profile=row.get('restoration_profile','default')
    if (flag is not True or not report or not plan.get('strict')
            or profile not in ('default','low','mu-based','regularized')
            or (profile in ('mu-based','regularized') and plan['backend'] != 'ipopt')
            or profile != result.continuation.get('restoration_profile','default')
            or row.get('ipopt_predictor') or 'seed_file_sha256' in row
            or row.get('work_form') not in ('bounded', 'bounded-projection')
            or report.get('limit') != 10 or len(steps) != 1 or steps != row.get('iterations')
            or type(steps[0]) is not int or not 0 <= steps[0] <= row['max_iterations'] - report['limit']
            or not 0 <= report.get('cpu_s',-1) <= row['solver_cpu_s']
            or not 1 <= len(report.get('primal', [])) <= report['limit']+1
            or any(not np.isfinite(v) or v<0 for v in report['primal'])
            or len(report.get('seed_sha256','')) != 64
            or set(kkt) != {'primal','stationarity','dual_sign','complementarity'}
            or any(not 0 <= v <= plan['tolerance'] for v in kkt.values())
            or kkt['primal'] != result.primal_residual):
        raise ValueError('Unverified arm restoration or final KKT residuals')


def check_update(plan,row,r):
    """Reject unlabelled substitutions of a different force or integration rule."""
    check_predictor(plan, row, r)
    check_restoration(plan, row, r)
    update=plan.get('configuration_update')
    if update is None:
        if plan.get('strict'):
            raise ValueError('Missing strict PMI integration mode')
        return
    reduced=r.objective_mode in ('fixed_mode_dwell','fixed_mode_retreat')
    expected=resting_update(update) if reduced else update
    seed = plan['seed']
    if plan.get('strict'):
        strict_status(plan, row)
        if not 0 <= r.primal_residual <= plan['tolerance']:
            raise ValueError('Strict primal bound exceeded')
        if not reduced:
            tight = row.get('tight_work', False)
            if (r.continuation.get('pmi_analytic_work',False) != row.get('analytic_work',False)
                    or list(r.continuation['friction_work_Nm']) != [1e-10 if tight else 1e-8]
                    or r.friction_speed_smoothing != (1e-9 if tight else 1e-6)
                    or list(r.continuation['normal_gap_Ns_m']) != [1e-8]
                    or r.continuation.get('pmi_work_form', 'direct') != row.get('work_form','direct')
                    or r.continuation.get('pmi_integration_scale',1.) != row.get('integration_scale',1.)):
                raise ValueError('Unmatched strict PMI contact profile')
    if seed == 'archived_motion':
        seed = 'smooth' if reduced else 'explicit'
        for key, field, default in [('pmi_work_form','work_form','direct'),
                                    ('pmi_integration_scale','integration_scale',1.)]:
            if key in r.continuation and r.continuation[key] != row.get(field,default):
                raise ValueError('Unmatched PMI work or integration profile')
        if (row.get('seed') != seed or row.get('method') != r.objective_mode or
                row.get('derivative_mode') != ('global' if reduced else plan['derivatives']) or
                row['derivative_mode'] != r.continuation['interval_derivatives']):
            raise ValueError('Unmatched PMI seed or derivatives')
    if (row.get('actual_update')!=expected or r.configuration_update!=expected
            or r.continuation.get('interval_backend')!=plan['backend']
            or (not reduced and r.continuation.get('interval_derivatives','global')
                !=plan.get('derivatives','global'))
            or r.continuation.get('initial_seed')!=seed
            or not plan.get('fixed_sites')
            or (not reduced and not r.continuation.get('fixed_sites'))):
        raise ValueError(f"Unmatched integration trial at interval {row['index']}")


def dwell_pulses(episode, direction, *, radius=None):
    """Map a normalized target load to physical free roots at the first loaded dwell."""
    from scipy.spatial.transform import Rotation
    from contact_transfer.perturbations import WrenchPulse
    from contact_transfer.multi_object import RigidCollection
    first = episode.trajectories[0]
    key = episode.keyframes[0]
    if (first.objective_mode!='fixed_mode_dwell' or not np.all(first.q==first.q[0])
            or not np.allclose(first.q[0],key.q,atol=2.e-5,rtol=0.) or np.any(first.v)):
        raise ValueError('Expected a validated fixed initial keyframe dwell')
    task = episode.problem.task_definition
    obj = task.object
    policy = task.configuration.disturbance
    u = np.asarray(direction,float)
    if (u.shape!=(3,) or not np.isfinite(u).all() or not np.linalg.norm(u)
            or not 0 < policy.validation_fraction < 1 or not np.isfinite(key.rho) or key.rho<=0):
        raise ValueError('Invalid direction or keyframe margin')
    scale = np.asarray(policy.target_scales)
    force_scales = scale[:3] if policy.kind=='base_force_joint_torque' else scale[3:]
    radius = key.rho if radius is None else radius
    if not 0 < radius <= key.rho:
        raise ValueError('Common radius exceeds validated target margin')
    local = radius*policy.validation_fraction*force_scales*(u/np.linalg.norm(u))
    qo=key.q[episode.problem.system.object_q]
    if isinstance(obj,RigidCollection):
        parts = [(name,body,qo[obj.q_slices[name]],weight)
                 for (name,body),weight in zip(obj.bodies.items(),policy.body_weights,strict=True)]
    else:
        if policy.kind=='base_force_joint_torque' and policy.base_frame!=obj.tree.root:
            raise ValueError('Expected the disturbance frame at the box root')
        parts = [('object',obj,qo,1.)]
    dt = float(first.dt.sum())
    start = episode.preparation + .375*dt
    pulses=[]
    for name,body,q,weight in parts:
        world = Rotation.from_quat(q[3:7]).apply(local*weight)
        pulses.append(WrenchPulse(name+'_urdf_'+body.tree.root,start,.25*dt,tuple(world)))
    return pulses


def replay(root, folder, out, *, substitute=False, torque_integration=None, release_duration_s=None, dwell_direction=None,
           recorded_factory=None, dwell_radius=None):
    plan=json.loads((folder/'planning.json').read_text())
    if not substitute and not plan['planned']:
        raise ValueError('Cannot execute a partial solve')
    archive=hashlib.sha256((root/plan['task']/'full/result.json').read_bytes()).hexdigest()
    if archive != plan['input_report_sha256']:
        raise ValueError('Archive does not match benchmark')
    out.mkdir(parents=True,exist_ok=False)
    if recorded_factory is not None and substitute:
        raise ValueError('Recomputed source keys require a complete trajectory')
    p, keys, old, old_contacts, _=(load_recorded_plan(root,plan['task'],model_directory=out/'models')
                                  if recorded_factory is None else recorded_factory(out))
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    results,contacts=list(old),list(old_contacts)
    indices=[r['index'] for r in plan['intervals']]
    all_indices=list(range(len(keys)-1))
    if (not indices or indices != sorted(set(indices).intersection(all_indices))
            or (not substitute and indices!=all_indices)):
        raise ValueError('Missing or duplicate interval')
    hashes = {}
    for row in plan['intervals']:
        k=row['index']
        endpoints=np.stack([keys[k].q,keys[k+1].q])
        digest=hashlib.sha256(endpoints.astype('<f8').tobytes()).hexdigest()
        path = folder/f'interval{k}.npz'
        hashes[k] = hashlib.sha256(path.read_bytes()).hexdigest()
        if ('accepted_times' in plan and 'solution_sha256' not in row
                or row.get('solution_sha256', hashes[k]) != hashes[k]):
            raise ValueError(f'Unmatched trajectory file at {k}')
        r=load_interval(path,digest)
        check_update(plan,row,r)
        cs=interval_contacts(p,k,keys[k],len(r.dt))
        if plan['policy']=='transcribe' and (
                r.continuation.get('initial_seed') != plan['seed']
                or r.continuation.get('interval_backend') != plan['backend']):
            raise ValueError(f'Unverified optimizer or initialization in {k}')
        if (not row['passed'] or row['endpoints_sha256']!=digest or row['objective']!=r.objective
                or not np.isfinite(r.q).all()
                or np.max(abs(r.q[[0,-1]]-endpoints))>2e-5 or not validate_interval(p,r,cs,audit_work=recorded_factory is not None)['passed']):
            raise ValueError(f'Rejected interval {k}')
        if (r.continuation.get('interval_backend',plan['backend'])!=plan['backend']
                or len(r.dt)!=row['steps']):
            raise ValueError(f'Backend or grid mismatch in {k}')
        contacts[k],results[k]=cs,r
    scope=dict(fresh_indices=indices,interval_sha256=hashes,archived_indices=sorted(set(all_indices)-set(indices)),
               input_report_sha256=archive,full_reoptimization=indices==all_indices)
    return execute(p,keys,results,contacts,out,scope,plan['task'],plan['backend'],torque_integration,
                   release_duration_s=release_duration_s,dwell_direction=dwell_direction,dwell_radius=dwell_radius)


def execute(p,keys,results,contacts,out,scope,task,backend,torque_integration,*,release_duration_s=None,dwell_direction=None,dwell_radius=None):
    """Run an already validated interval sequence and record its exact scope."""
    structure=[r.continuation.get('structure',interval_structure(cs,len(r.dt)))
               for r,cs in zip(results,contacts)]
    episode=FullEpisode(p,keys,results,contacts,torque_integration=torque_integration,
                        release_duration_s=release_duration_s)
    write_json(out/'input.json',dict(task=task,backend=backend,case_id=episode.identity()[0],
               plan_id=episode.identity()[1],structure=structure,scope=scope,release_duration_s=episode.release_duration_s))
    pulses = [] if dwell_direction is None else dwell_pulses(episode,dwell_direction,radius=dwell_radius)
    if pulses:
        scope['dwell_test']=dict(direction=list(dwell_direction),rho=float(keys[0].rho),
            fraction=p.task_definition.configuration.disturbance.validation_fraction,
            pulses=[x.to_dict() for x in pulses])
        if dwell_radius is not None:
            scope['dwell_test']['common_radius']=dwell_radius
    wall, cpu = time.perf_counter(), time.process_time()
    trace,controller,scene,geometry=run_full_episode(episode,out/'native',disturbances=pulses,
        progress=lambda t,d: print(f'{t:.1f}/{d:.1f}',flush=True))
    run_times = dict(wall_s=time.perf_counter()-wall, cpu_s=time.process_time()-cpu)
    report=assess(episode,trace,controller,scene,geometry=geometry)
    report['run_full_episode_timing'] = run_times
    report['torque_prediction'] = [s.diagnostics() for s in controller.servos
                                   if getattr(s, 'midpoint', False)]
    report['scope']=scope
    report['passive_objects']={name:trace.metadata[name] for name in
        ('object_equality_constraints_used','object_actuators','free_object_roots',
         'object_pose_prescribed','attachments','external_disturbances')}
    report['native']={name:trace.metadata[name] for name in
        ('scene_sha256','compiled_model_sha256','timestep','controller_configuration',
         'engine_version','plan_id','case_id','contacts_enabled')}
    report['native']['initial_pose_sha256']=hashlib.sha256(
        np.r_[trace.q[0],trace.object_pose[0].ravel()].astype('<f8').tobytes()).hexdigest()
    write_json(out/'result.json',report)
    print(task,backend,report['execution_passed'],report['task_metrics'])
    return report['execution_passed']


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--release-duration',type=float,metavar='SECONDS',help='2F-85 tendon opening time')
    parser.add_argument('--torque-integration',choices=TORQUE_INTEGRATIONS,
                        help='Override the torque servo only, preserving the optimized plan and task')
    parser.add_argument('--substitute',action='store_true',
                        help='Replace only the listed intervals of the revalidated archive')
    parser.add_argument('--dwell-direction',type=float,nargs=3,
                        help='Initial keyframe disturbance direction in task coordinates')
    args=parser.parse_args()
    raise SystemExit(0 if replay(args.root,args.input,args.output,substitute=args.substitute, torque_integration=args.torque_integration,
                                  release_duration_s=args.release_duration,dwell_direction=args.dwell_direction) else 1)
