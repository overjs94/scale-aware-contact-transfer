"""Verify a matched planner x torque-controller MuJoCo study from raw recordings."""
import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.full_validation import _native_blocks, numeric_contact
from export_full_recording import load_recorded_plan
from audit_integration import audit, check_interval, compare_inputs
from report_sequences import digest, native, read_json, same


def control_signature(configuration):
    return {k: v for k, v in configuration.items() if k not in ('torque_integration','pmi_arms')}


def force_metrics(folder, point_arms, times):
    """Normal feedback error at the point tools, including approach and release."""
    rows = read_json(folder/'native'/'control.json')
    if not point_arms or len(rows)!=len(times) or not np.array_equal([r['time'] for r in rows],times):
        raise ValueError('Missing or unaligned point-tool samples')
    normal = np.asarray([r['force_error'] for r in rows])[:,point_arms,5]
    if not np.isfinite(normal).all():
        raise ValueError('Nonfinite normal force error')
    return dict(control_sha256=digest(folder/'native'/'control.json'),
                point_indices=point_arms,
                point_normal_rmse_N=float(np.sqrt(np.mean(normal**2))),
                point_normal_rmse_by_arm_N=np.sqrt(np.mean(normal**2,axis=0)).tolist(),
                point_normal_max_error_N=float(np.max(abs(normal))))


def trace_metrics(folder, report, mode):
    """The measured joint statistics exclude passive joints and position drivers."""
    with np.load(folder/'native'/'execution.npz', allow_pickle=False) as f:
        metadata = json.loads(str(f['metadata_json']))
        ctrl = metadata['controller_configuration']
        if ctrl['torque_integration'] != mode:
            raise ValueError('Wrong torque controller')
        ts, q, reference, tau = f['time'], f['q'], f['q_reference'], f['torque']
        if (len(tau)<2 or len(ts)!=len(tau)+1 or q.shape!=reference.shape or
                q.shape!=(len(ts),tau.shape[1]) or not np.all(np.diff(ts)>0)):
            raise ValueError('Unaligned execution arrays')
        if not all(np.isfinite(x).all() for x in (ts,q,reference,tau)):
            raise ValueError('Nonfinite execution')
        selected = np.asarray(metadata['actuator_modes']) == 'torque'
        if not selected.any():
            raise ValueError('A torque arm is required')
        predictions = report['torque_prediction']
        if (bool(ctrl['pmi_arms']) != (mode == 'pmi')
                or len(predictions)!=len(ctrl['pmi_arms'])
                or any(record['steps'] != len(tau) or record['observed_steps'] != len(tau)-1
                       or not np.isfinite(record['max_impulse_residual'])
                       or record['max_impulse_residual']>1e-11 for record in predictions)):
            raise ValueError('Missing or unconverged midpoint predictions')
        def rms(x):
            return float(np.sqrt(np.mean(x*x)))
        settings = json.dumps(metadata['contact_settings'],sort_keys=True).encode()
        return dict(steps=len(tau),reference_sha256=hashlib.sha256(reference.tobytes()).hexdigest(),
                    time_sha256=hashlib.sha256(ts.tobytes()).hexdigest(),
                    physics_sha256=hashlib.sha256(settings).hexdigest(),
                    reference_id=metadata['reference_id'],arm_models=metadata['arm_models'],
                    joint_names=metadata['joint_names'],actuator_modes=metadata['actuator_modes'],
                    joint_rmse=rms((q-reference)[:,selected]),torque_rms=rms(tau[:,selected]),
                    torque_increment_rms=rms(np.diff(tau[:,selected],axis=0)))


def common_work(problem, keys, folder, plan):
    """Common mid-configuration diagnostic, independent of the planner quadrature.

    The panel has no passive hinge, loads or unmodelled actuation in the NLP.
    Use actual per-joint increments and one midpoint contact Jacobian for ALL
    schemes. This is a consistency diagnostic, not the execution work.
    """
    if plan['task'] != 'panel' or any(r.floating_base for r in problem.robots):
        raise ValueError('The panel work audit requires fixed arms and one free panel')
    system = problem.system
    blocks = list(_native_blocks(problem))
    obj, oq, ov = blocks[-1]
    if system.external_load is not None or system.object_passive_bias is not None:
        raise ValueError('Additional loads require explicit work terms')
    errors, contact_work = [], []
    for row in plan['intervals']:
        k = row['index']
        r = load_interval(folder/f'interval{k}.npz',row['endpoints_sha256'])
        contacts = interval_contacts(problem,k,keys[k],len(r.dt))
        for j,h in enumerate(r.dt):
            q,qn = r.q[j:j+2]
            v,vn = r.v[j:j+2]
            dq = .5*h*(v+vn)
            qm = .5*(q+qn)
            qm[oq] = obj.integrate(q[oq],.5*dq[ov])
            for _,qs,vs in blocks[:-1]:
                dq[vs] = qn[qs]-q[qs]
            P = np.zeros(system.nv)
            for c in contacts:
                P += numeric_contact(problem,c,qm)[1].T@r.impulses[c.name][j]
            contact_work.append(float(P@dq/h))
            load = np.asarray(system.B)@r.tau[j]+P/h
            for body,qs,vs in blocks:
                delta = body.energy(qn[qs],vn[vs])-body.energy(q[qs],v[vs])
                errors.append(abs(float(delta-dq[vs]@load[vs])))
    return dict(max_tree_error_J=max(errors),sum_abs_tree_error_J=sum(errors),
                positive_contact_J=sum(max(x,0.) for x in contact_work),
                net_contact_J=sum(contact_work))


def budget_comparison(base, treatment, repeat):
    """Check a repeat of each timeout index using the same raised limit.

    The baseline trajectory used for the two recorded executions must be
    byte-identical. Report this timing in addition to the original attempt.
    """
    a,b,r = [read_json(folder/'planning.json') for folder in (base,treatment,repeat)]
    same(a,r,('task','policy','seed','fixed_sites','backend','input_report_sha256','configuration_update'))
    failed = [x['index'] for x in b['intervals'] if 'retry' in x]
    if (not failed or failed != [x['index'] for x in r['intervals']] or
            b['retry_budget'] != r['budget'] or any('retry' in x for x in a['intervals'])):
        raise ValueError('Different retry schedules')
    limits = [a['budget']]*len(a['intervals'])
    before = [x['total_cpu_s'] for x in a['intervals']]
    after = [x['total_cpu_s'] for x in b['intervals']]
    for row in r['intervals']:
        k = row['index']
        same(a['intervals'][k],row,('passed','endpoints_sha256','initial_sha256','steps','nx','ng','objective'))
        if not row['passed'] or digest(base/f'interval{k}.npz')!=digest(repeat/f'interval{k}.npz'):
            raise ValueError('Baseline repeat has a different solution')
        retry = b['intervals'][k]['retry']
        if retry['budget']!=r['budget']:
            raise ValueError('Inconsistent retry budget')
        limits[k] = r['budget']
        before[k] = row['total_cpu_s']
        after[k] = retry['total_cpu_s']
    return dict(budget_s=limits,repeated_indices=failed,
                baseline_cpu_s=sum(before),pmi_cpu_s=sum(after),
                baseline_including_repeat_cpu_s=a['total_cpu_s']+r['total_cpu_s'],
                pmi_including_timeout_cpu_s=b['total_cpu_s'])


def planning_diagnostics(trials, root):
    """Recheck a set of complete panel plans without claiming physical execution."""
    first = read_json(trials[0]/'planning.json')
    if first['input_report_sha256']!=digest(root/'panel/full/result.json'):
        raise ValueError('Unmatched panel archive')
    results = {}
    with TemporaryDirectory() as td:
        problem, keys, *_ = load_recorded_plan(root,'panel',model_directory=Path(td)/'models')
        for folder in trials:
            plan = read_json(folder/'planning.json')
            compare_inputs(first,plan)
            name = plan['configuration_update']
            rows = plan['intervals']
            if (name in results or plan['backend']!=first['backend'] or not plan['planned']
                    or [r['index'] for r in rows]!=list(range(len(keys)-1))
                    or not all(r['passed'] for r in rows)
                    or plan['objective']!=sum(r['objective'] for r in rows)):
                raise ValueError('Expected distinct, complete panel plans with one solver')
            checks = [check_interval(problem,keys,folder,plan,r) for r in rows]
            results[name] = dict(planning_sha256=digest(folder/'planning.json'),
                                 objective=plan['objective'],cpu_including_timeouts_s=plan['total_cpu_s'],
                                 common_work=common_work(problem,keys,folder,plan),
                                 native_max_tree_error_J=max(c['work']['max_body_defect_J'] for c in checks),
                                 native_positive_contact_J=sum(c['work']['positive_contact_work_J'] for c in checks))
    return results


def matched_control(trials, root, repeat=None):
    with TemporaryDirectory() as td:
        problem, keys, *_ = load_recorded_plan(root, 'panel', model_directory=Path(td)/'models')
        report = _matched_control(trials, root, problem, keys)
    if repeat is not None:
        by_name = {entry['update']:d for d,entry in zip(trials, report['trials'])}
        report['matched_timing'] = budget_comparison(by_name['contact_coordinate_midpoint'],
                                                    by_name['contact_pmi_secant'],repeat)
    return report


def _matched_control(trials, root, problem, keys):
    result = audit(trials,root)
    seen = set()
    first = None
    points = [i for i,c in enumerate(problem.hardware_capabilities) if c.kind=='P']
    torque = [i for i,s in enumerate(problem.specs) if s['controller']!='position']
    for folder, entry in zip(trials,result['trials']):
        plan = read_json(folder/'planning.json')
        update = plan['configuration_update']
        if (not plan['planned'] or update in seen or
                plan['backend'] != result['trials'][0]['backend']):
            raise ValueError('Need distinct, complete plans from the same backend')
        seen.add(update)
        entry['common_work'] = common_work(problem, keys, folder, plan)
        entry['initial_budget_s'] = plan['budget']
        entry['retry_budget_s'] = plan.get('retry_budget')
        entry['timeouts'] = [r['index'] for r in plan['intervals'] if 'retry' in r]
        entry['timeout_cpu_s'] = sum(r['retry']['failed_attempt']['total_cpu_s']
                                     for r in plan['intervals'] if 'retry' in r)
        entry['controllers'] = {}
        for mode, subdir in (('sampled','replay'),('pmi','replay_pmi')):
            replay = folder/subdir
            report, state = native(folder,plan['task'],plan['backend'],plan,
                                   run_folder=replay,archive_root=root)
            same(entry['native'],report['native'],('plan_id','case_id','engine_version',
                                                    'scene_sha256','compiled_model_sha256','timestep'))
            if report['scope'] != read_json(folder/'replay/input.json')['scope']:
                raise ValueError('Different interval substitution scope')
            if control_signature(entry['native']['controller_configuration']) != control_signature(
                    report['native']['controller_configuration']):
                raise ValueError('Torque integration must be the only controller change')
            stats = trace_metrics(replay,report,mode)
            if mode=='pmi' and report['native']['controller_configuration']['pmi_arms']!=torque:
                raise ValueError('Incomplete torque arm coverage')
            with np.load(replay/'native'/'execution.npz',allow_pickle=False) as raw:
                stats.update(force_metrics(replay,points,raw['time'][:-1]))
            if first is None:
                first = stats
            same(first,stats,('physics_sha256','arm_models','joint_names','actuator_modes'))
            if mode == 'sampled':
                initial = state
                reference = stats
            else:
                same(reference,stats,('steps','reference_id','reference_sha256','time_sha256'))
                if not np.array_equal(initial,state):
                    raise ValueError('Controllers started from different initial states')
            stats = {k:v for k,v in stats.items() if k not in ('arm_models','joint_names','actuator_modes')}
            for key in ('execution_sha256','execution_passed','task_passed','tracking_passed',
                        'object_tracking','task_metrics','torque_prediction','maintained_contact_fraction',
                        'sampled_interface_wrench_capability','jaw_force','effort_limit_events',
                        'unexpected_loaded_contact_penetrations_m','run_full_episode_timing','native'):
                stats[key] = report[key]
            entry['controllers'][mode] = stats
    if not {'contact_pmi_secant','contact_coordinate_midpoint'}.issubset(seen):
        raise ValueError('Missing pre/post PMI plans')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--baseline-repeat',type=Path)
    parser.add_argument('--work-only',action='store_true',help='Independent planning diagnostics only')
    parser.add_argument('trials',type=Path,nargs='+')
    args = parser.parse_args()
    if args.work_only and args.baseline_repeat:
        parser.error('--baseline-repeat requires the physical replay audit')
    data = (planning_diagnostics(args.trials,args.root) if args.work_only else
            matched_control(args.trials,args.root,args.baseline_repeat))
    write_json(args.output,data)
