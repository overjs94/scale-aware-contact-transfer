"""Audit same-input planning trials and matched full, free-object MuJoCo runs."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from audit_integration import check_interval, compare_inputs
from contact_transfer.full_recording import write_json
from export_full_recording import load_recorded_plan
from report_sequences import compare_decisions, digest, native, read_json, same


def planning(root, folders):
    """Recompute independent physics checks, also on partial and failed attempts."""
    first = read_json(folders[0]/'planning.json')
    task = first['task']
    if (not first['fixed_sites'] or first['seed'] != 'smooth' or
            first['input_report_sha256'] != digest(root/task/'full/result.json')):
        raise ValueError('Expected certified keyframes and fixed contact sites')
    trials = {}
    with TemporaryDirectory() as td:
        p, keys, *_ = load_recorded_plan(root, task, model_directory=Path(td)/'models')
        indices = list(range(len(keys)-1))
        if [r['index'] for r in first['intervals']] != indices or not first['planned']:
            raise ValueError('The first trial must cover the whole sequence')
        for folder in folders:
            plan = read_json(folder/'planning.json')
            rows = plan['intervals']
            ids = [r['index'] for r in rows]
            if (not ids or ids != sorted(set(ids)) or not set(ids).issubset(indices)
                    or plan['keyframes'] != len(keys) or folder.name in trials):
                raise ValueError('Invalid trial or interval set')
            compare_inputs(dict(first, intervals=[first['intervals'][k] for k in ids]), plan)
            verified = []
            for row in rows:
                check = check_interval(p, keys, folder, plan, row)
                if check is not None:
                    verified.append(check)
            complete = len(verified) == len(indices)
            expected = sum(r['objective'] for r in rows) if complete else None
            if plan['planned'] != complete or plan.get('objective') != expected:
                raise ValueError('Invalid completion or sequence cost')
            totals = {k: sum(r[k] for r in rows) for k in ('total_cpu_s','total_wall_s')}
            if any(plan.get(k, v) != v or not np.isfinite(v) for k,v in totals.items()):
                raise ValueError('Invalid interval timing')
            workers = plan.get('workers',1)
            wall = plan.get('sequence_wall_s')
            if (not isinstance(workers,int) or not 1 <= workers <= len(ids)
                    or (workers>1 and wall is None)
                    or (wall is not None and (not np.isfinite(wall) or wall<=0))):
                raise ValueError('Invalid worker or clock record')
            delta = None
            if (complete and plan['backend']==first['backend']
                    and plan['configuration_update']==first['configuration_update']):
                delta = compare_decisions(folders[0],folder,len(indices))
            trials[folder.name] = dict(
                plan_sha256=digest(folder/'planning.json'), backend=plan['backend'],
                update=plan['configuration_update'], attempted=ids,
                passed=[v['index'] for v in verified], objective=expected,
                workers=workers, sequence_wall_s=wall, max_repeat_difference=delta,
                max_residuals={k:max(v['residuals'].get(k,0.) for v in verified)
                               for k in sorted(set().union(*(v['residuals'] for v in verified)))},
                **totals)
    return trials


def executions(root, runs):
    """Check the plan, contact and controller inputs. Compare actual closed-loop outputs."""
    trials = {}
    for run in runs:
        folder = run.parent
        plan = read_json(folder/'planning.json')
        report, initial = native(folder,plan['task'],plan['backend'],plan,
                                 run_folder=run,archive_root=root)
        meta = report['native']
        control = meta['controller_configuration'].copy()
        mode = control.pop('torque_integration')
        ids = list(range(plan['keyframes']-1))
        scope = dict(fresh_indices=ids,archived_indices=[],full_reoptimization=True,
                     input_report_sha256=plan['input_report_sha256'])
        if (not plan['planned'] or not all(r['passed'] for r in plan['intervals'])
                or report['scope'] != scope or read_json(run/'input.json')['scope'] != scope
                or mode in trials or control['mode']!='hybrid_feedback'):
            raise ValueError('Full matched replays required')
        with np.load(run/'native/execution.npz',allow_pickle=False) as trace:
            modes = json.loads(str(trace['metadata_json']))['actuator_modes']
            t, ref = trace['time'], trace['q_reference']
            tau = trace['torque'][:,np.asarray(modes)=='torque']
            if not tau.size or not np.isfinite(tau).all():
                raise ValueError('Missing torque measurements')
        if not trials:
            baseline = (meta,control,initial,modes,t,ref,tau)
        m0, c0, x0, a0, t0, ref0, u0 = baseline
        same(m0,meta,('plan_id','case_id','engine_version','scene_sha256',
                      'compiled_model_sha256','initial_pose_sha256','timestep'))
        if (control!=c0 or modes!=a0 or not np.array_equal(initial,x0) or
                not np.array_equal(t,t0) or not np.array_equal(ref,ref0)):
            raise ValueError('Unmatched state, clock, reference or controller')
        trials[mode] = dict(execution_sha256=report['execution_sha256'],plan_id=meta['plan_id'],
                            samples=len(t),duration_s=report['duration_s'],passed=report['execution_passed'],
                            max_closed_loop_torque_difference_Nm=float(np.max(abs(tau-u0))),
                            metrics=report['task_metrics'],contact=report['maintained_contact_fraction'])
    return trials


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,required=True)
    ap.add_argument('--plans',nargs='+',type=Path)
    ap.add_argument('--runs',nargs='+',type=Path)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    if not (args.plans or args.runs):
        ap.error('Specify planning records, native replays or both')
    out={}
    if args.plans:
        out['planning']=planning(args.root,args.plans)
    if args.runs:
        out['executions']=executions(args.root,args.runs)
    write_json(args.output,out)
