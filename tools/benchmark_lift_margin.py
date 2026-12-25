"""Test effort-aware handover control, then ablate only source wrench robustness."""
import argparse
from copy import deepcopy
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
from tempfile import TemporaryDirectory

import casadi as ca
import numpy as np

from benchmark_pmi_handover import METHODS, protocol, scenarios
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_recording import write_json
from contact_transfer.perturbations import WrenchPulse
from contact_transfer.transfer_lift import setup, optimize_lift, measured_envelopes, GROUPS
from replay_lift import assemble, assess, execution_plan_id, joint_check, run
from report_sequences import read_json, same, digest

BASE = Path('configs/transfer-lift-reserve.json')
STUDY = Path('docs/validation/pmi-margin/protocol.json')
PREVIOUS = Path('docs/validation/pmi-integrated/handover')
MODES = ('on', 'off')


def config(mode):
    if mode not in MODES:
        raise ValueError('Unknown source treatment')
    return dict(read_json(BASE), shared_tool=True, cito_small_barrier=True,
                source_robustness=mode == 'on')


def plan(job):
    root, mode, method = job
    out = root/mode/f'rb5-{method}'
    out.mkdir(parents=True, exist_ok=False)
    prev = ca.GlobalOptions.getMaxNumDir()
    try:
        ca.GlobalOptions.setMaxNumDir(16)
        problem = setup(out, 'rb5', config(mode))
        result = optimize_lift(problem,method,out,strict_pmi=True)
    finally:
        ca.GlobalOptions.setMaxNumDir(prev)
    if not result['planned']:
        raise RuntimeError(f'Planning failed in {out}')


def treatments(root):
    records, bounds = {}, {}
    for mode in MODES:
        records[mode], bounds[mode], _ = protocol(root/mode, 'mix')
        for method, record in records[mode].items():
            source = record['source']
            if (record['config'] != config(mode) or not source['source_refinement_enabled']
                    or source['source_robustness_enabled'] != (mode=='on')
                    or source['source_balance_cases'] != (64 if mode=='on' else 1)
                    or not source['source_certificate'] or source['source_validation_residual'] > 2.e-6
                    or source['source_forces_transferred']):
                raise ValueError('Wrong source treatment')
    for method in METHODS:
        a,b = (records[k][method] for k in MODES)
        same(a,b,('backend','support','support_tools','budget','tolerance','max_iterations',
                  'configuration_update','derivatives'))
        same(a['source'],b['source'],('origin','source_positions_before_m','source_normals',
             'source_group_ids','source_to_target_scale','source_object','source_object_rotation_world',
             'effective_source_refinement','source_rho_before'))
        for x,y in zip(a['intervals'],b['intervals'],strict=True):
            same(x,y,('index','steps','nx','ng','method','structure'))
    same(bounds['on'], bounds['off'], ('window_s',))
    return bounds


def force_cases(bounds, spec):
    """One common physical pulse per direction across both methods and treatments."""
    fraction = spec['fraction']
    start, duration = spec['start_s'], spec['duration_s']
    if not 0 < fraction < 1 or not duration > 0:
        raise ValueError('Require an interior fraction and positive duration')
    groups = []
    for mode in MODES:
        low, high = bounds[mode]['window_s']
        if not low <= start < start+duration <= high:
            raise ValueError('Pulse outside the loaded interval')
        for method in METHODS:
            rows = bounds[mode]['bounds'][method]
            if [r['cell'] for r in rows] != list(range(len(rows))) or not rows:
                raise ValueError('Missing or unordered bounds')
            for r in rows:
                if r['vertices']!=64 or not 0 <= r['primal_residual'] < 2.e-6:
                    raise ValueError('Uncertified cell')
                groups.append(r['rho']*np.array(r['scale'][3:],float))
    limits = np.min(groups,axis=0)
    if limits.shape!=(3,) or not np.all(np.isfinite(limits) & (limits>0)):
        raise ValueError('Expected finite positive force bounds')
    cases = {'nominal':{}}
    for axis,name in enumerate('xyz'):
        for sign, label in ((1,'positive'),(-1,'negative')):
            f = tuple(sign*fraction*limits[axis]*np.eye(3)[axis])
            pulse = WrenchPulse('panel',start,duration,f)
            cases[f'{name}_{label}'] = dict(disturbances=[pulse])
    return limits.tolist(),cases


def control_cases():
    cfg = read_json(PREVIOUS/'summary.json')['protocol']
    _, cases = scenarios(cfg['bounds'].values(),cfg['window_s'])
    return {'nominal':{},**cases}


def execute(job):
    folder,out,options,control = job
    print(out,flush=True)
    return run(folder,out,read_json(folder/'planning.json')['config'],
               control='admittance', match_point_mu=True, **control, **options)


def jobs(root, stage, cases, control, *, replay_root=None):
    replay_root = root if replay_root is None else replay_root
    for name, options in cases.items():
        for method in METHODS:
            for mode in (MODES if stage=='ablation' else ('previous',)):
                folder = PREVIOUS/method if stage=='control' else root/'plans'/mode/f'rb5-{method}'
                yield folder, replay_root/stage/mode/method/name, options, control


def check_inputs(meta, result, options, control, identity):
    same(meta, result, ('compiled_model_sha256','plan_id','case_id','engine_version',
                        'actuator_modes','attachments','timestep','guard','servo_reserve',
                        'admittance_time_constant_s'))
    same(control, meta, control.keys())
    plant = options.get('plant')
    if meta.get('plant')!=plant or result.get('plant')!=plant:
        raise ValueError('Unmatched physical plant')
    if (meta['plan_id'] != identity or meta['timestep'] != .001 or meta['attachments']
            or meta['engine'] != 'mujoco' or meta['object_names'] != ['panel','rby_urdf_base']
            or meta['lift_control'] != 'admittance' or meta['mobile_base_pose_prescribed']
            or meta['object_pose_prescribed'] or result['native_point_mu'] != (plant['point_mu'] if plant else .8)
            or result['control'] != 'admittance'):
        raise ValueError('Replay does not match the planned handover')
    offsets = options.get('initial_translation_offsets', {})
    pulses = json.loads(json.dumps([p.to_dict() for p in options.get('disturbances', [])]))
    for data in (meta,result):
        if (data.get('external_disturbances',[]) != pulses
                or data.get('initial_translation_offsets_world_m',{}) != offsets):
            raise ValueError('Unexpected physical perturbation')


def audit_trial(p, mobile, result_dir, options, control, *, diagnostics=None):
    """Independently rescore tracking, contact, effort and release from the native data."""
    result = read_json(result_dir/'result.json')
    path = result_dir/'execution.npz'
    trace = ExecutionTrace.load(path)
    check_inputs(trace.metadata, result, options, control, execution_plan_id(mobile))
    if not np.allclose(trace.time, np.arange(8001)*.001, rtol=0., atol=1.e-12):
        raise ValueError('Incomplete handover trace')
    initial_panel = np.array(p.case.data['keyframes'][0]['object_pose'],float)
    initial_panel[:3] += options.get('initial_translation_offsets',{}).get('panel',[0.,0.,0.])
    np.testing.assert_allclose(trace.object_pose[0,0], initial_panel, atol=1.e-12, rtol=0.)
    np.testing.assert_allclose(trace.object_pose[0,1], [0.,0.,0.,0.,0.,0.,1.], atol=1.e-12, rtol=0.)
    np.testing.assert_allclose(trace.q[0],trace.q_reference[0],atol=1.e-12,rtol=0.)
    robots = (p.case.rby,p.case.panda)
    expected_names = [prefix+n for robot,prefix in zip(robots,('rby_','panda_')) for n in robot.joint_names]
    if (trace.metadata['joint_names'] != expected_names
            or trace.metadata['actuator_modes'] != ['torque' if 'wheel' in n else 'position' for n in expected_names]):
        raise ValueError('Unexpected actuator order or control modes')
    verdict = assess(p, trace)
    same(json.loads(json.dumps(verdict,default=lambda a:a.tolist())), result,
         set(verdict)-{'execution_passed'})
    effort = joint_check(p, trace)
    histories = {}
    data=p.case.data
    if 'plant' in options:
        data=dict(data,optimization=dict(data['optimization'],point_mu=options['plant']['point_mu']))
    envelopes = measured_envelopes(data, p.source, trace, histories=histories)
    passed = verdict['execution_passed'] and all(v['passed'] for v in envelopes.values()) and effort['passed']
    if (result['tracking_contact_passed'] != verdict['execution_passed'] or result['envelopes'] != envelopes
            or result['joint_check'] != effort or passed != result['execution_passed']):
        raise ValueError('Inconsistent measured execution result')
    # No gripper idealization. Include both opposing pads in the retention test.
    retention = result['loaded_contact_fractions'] + result['after_handover_fractions']
    loaded, after = retention[:4], retention[4:]
    counts = [round((1.-f)*4000) for f in loaded] + [round((1.-f)*2001) for f in after]
    joint_ids = trace.metadata['servo_reserve']['indices']
    if joint_ids != [j for j,n in enumerate(expected_names) if 'wheel' not in n]:
        raise ValueError('Incomplete position servo coverage')
    peak = np.asarray(effort['peak'])[joint_ids]
    limits = np.asarray(effort['limits'])[joint_ids]
    if np.max(peak/limits) > control['guard']['servo']['limit_fraction']+1.e-8:
        raise ValueError('Measured servo exceeded its reserved range')
    t, moment, _ = histories[GROUPS[0]]
    amplitude = np.max(abs(moment),axis=1)
    normal = histories[GROUPS[2]][2][:,2]
    if diagnostics is not None:
        times = histories[GROUPS[2]][0]
        reserve = trace.metadata['servo_reserve']
        idx = int(np.argmax(reserve['peak_requested_ratio']))
        diagnostics.update(
            worst_requested_joint=expected_names[joint_ids[idx]],
            peak_requested_ratio=max(reserve['peak_requested_ratio']),
            shaped_servo_samples=sum(reserve['affected_samples']),
            min_support_margin_Nm=float(result['min_effort_margin']),
            below_2N_ticks=int(np.sum(normal<2.)),
            below_4N_ticks=int(np.sum(normal<4.)),
            point_minima_N=[float(histories[g][2][:,2].min()) for g in GROUPS[1:]],
            point_ticks=len(times))
    return dict(execution_passed=passed, continuous_passed=passed and not any(counts),
                minimum_retention=min(retention), missed_by_contact=counts,
                peak_moment_Nm=float(amplitude.max()), peak_moment_time_s=float(t[amplitude.argmax()]),
                min_external_normal_N=float(normal.min()), max_effort_ratio=effort['max_ratio'],
                saturated_samples=sum(effort['saturated_samples']),
                final_error_m=result['keyframe_errors_m_rad'][-1][0],
                model=result['compiled_model_sha256'], initial_pose=result['initial_pose_sha256'],
                plan_id=result['plan_id'], trace_sha256=digest(path), result_sha256=digest(result_dir/'result.json'))


def verify_pairs(stage, rows, cases):
    treatments = MODES if stage == 'ablation' else ('previous',)
    for mode in treatments:
        for method in METHODS:
            table = rows[mode][method]
            if set(table)!=set(cases):
                raise ValueError('Missing paired trial')
            for label, row in table.items():
                same(table['nominal'],row,('model','plan_id'))
                if 'initial_translation_offsets' not in cases[label]:
                    same(table['nominal'],row,('initial_pose',))
                same(rows[mode][METHODS[0]][label], row, ('model','initial_pose'))
                same(rows[treatments[0]][method][label],row,('model',))
                if stage == 'control':
                    original = read_json(PREVIOUS/'shorter/summary.json')['trials'][method][label]
                    if (row['initial_pose']!=original['initial_pose_sha256']
                            or row['plan_id']!=original['plan_id'] or row['model']!=original['model']):
                        raise ValueError('Control ablation changed the original initial state, plan or physics')


def audit_stage(root, stage, cases, control, *, replay_root=None):
    checks = {}
    for folder,out,options,_ in jobs(root,stage,cases,control,replay_root=replay_root):
        mode, method, label = out.parts[-3:]
        if (mode,method) not in checks:
            report = read_json(folder/'planning.json')
            with TemporaryDirectory() as temp:
                p = setup(Path(temp),'rb5',report['config'])
                mobile = assemble(p,folder,report)
            if stage=='ablation' and report['source'] != p.source:
                raise ValueError('Regenerated source refinement differs')
            checks[mode,method] = p,mobile,{}
        p,mobile,trials = checks[mode,method]
        trials[label] = audit_trial(p,mobile,out,options,control)
    rows = {}
    for (mode,method),(_,_,trials) in checks.items():
        rows.setdefault(mode,{})[method]=trials
    verify_pairs(stage,rows,cases)
    return rows


def dispatch(fn, tasks, workers):
    if workers == 1:
        return list(map(fn,tasks))
    with ProcessPoolExecutor(max_workers=workers,mp_context=multiprocessing.get_context('spawn')) as pool:
        return list(pool.map(fn,tasks))


def verify_followup(original, repeat, floor):
    """A controller-only change must leave every arm plan and physical case intact."""
    expected = deepcopy(original['protocol'])
    expected['control']['guard']['normal_reference_min_N'] = floor
    if repeat['protocol'] != expected or not repeat['after_inspection']:
        raise ValueError('Invalid controller follow-up')
    same(original,repeat,('common_force_limits_N',))
    _, cases = force_cases(original['bounds'],expected['pulses'])
    for record in (original, repeat):
        verify_pairs('ablation',record['ablation'],cases)
    for mode in MODES:
        for method in METHODS:
            for label in cases:
                a,b = (r['ablation'][mode][method][label] for r in (original,repeat))
                same(a,b,('model','initial_pose','plan_id'))


def followup(root, spec, limits, cases, floor, workers, audit_only):
    """Rerun all direction pairs on saved trajectories, keeping original results."""
    if not np.isfinite(floor) or floor <= 0 or floor == spec['control']['guard']['normal_reference_min_N']:
        raise ValueError('Use a different, positive finite preload')
    previous = read_json(root/'summary.json')
    if previous['protocol'] != spec or previous['common_force_limits_N'] != limits:
        raise ValueError('Complete the main comparison with the same protocol first')
    output = root/f'floor{floor:g}'
    protocol = deepcopy(spec)
    control = protocol['control']
    control['guard']['normal_reference_min_N'] = floor
    if not audit_only:
        dispatch(execute,jobs(root,'ablation',cases,control,replay_root=output),workers)
    rows = audit_stage(root,'ablation',cases,control,replay_root=output)
    result = dict(after_inspection=True,protocol=protocol,common_force_limits_N=limits,ablation=rows)
    verify_followup(previous,result,floor)
    write_json(output/'summary.json',result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--stage',choices=('control','plan','ablation','audit','all'),default='all')
    parser.add_argument('--followup-floor-N',type=float,dest='floor',
                        help='After the main comparison, repeat all paired trials on the saved plans '
                             'with this external normal reference minimum (ablation or audit stage)')
    args=parser.parse_args()
    if args.floor is not None and args.stage not in ('ablation','audit'):
        parser.error('Follow-up requires --stage ablation or --stage audit')
    if args.workers < 1:
        parser.error('Expect a positive worker count')
    root=args.output
    spec=read_json(STUDY)
    control=spec['control']
    if args.stage in ('all','control'):
        dispatch(execute,jobs(root,'control',control_cases(),control),args.workers)
    if args.stage in ('all','plan'):
        dispatch(plan,[(root/'plans',k,m) for k in MODES for m in METHODS],args.workers)
    if args.stage in ('all','ablation','audit'):
        bounds=treatments(root/'plans')
        limits,cases=force_cases(bounds,spec['pulses'])
        if args.floor is not None:
            return followup(root,spec,limits,cases,args.floor,args.workers,args.stage=='audit')
        if args.stage!='audit':
            dispatch(execute,jobs(root,'ablation',cases,control),args.workers)
        result = dict(protocol=spec, bounds=bounds, common_force_limits_N=limits,
                      control=audit_stage(root,'control',control_cases(),control),
                      ablation=audit_stage(root,'ablation',cases,control))
        write_json(root/'summary.json',result)


if __name__ == '__main__':
    main()
