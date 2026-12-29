"""Audit full matched Sec. IV trials. Require a native trace for every complete plan."""
import argparse
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from contact_transfer.discretization import SCHEMES
from contact_transfer.equation_contract import literal_integration
from contact_transfer.full_recording import load_interval,write_json
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.full_validation import validate_interval
from export_full_recording import load_recorded_plan
from replay_sequence import check_update
from report_sequences import digest,native,read_json,same


def compare_inputs(a,b):
    same(a,b,('task','input_report_sha256','policy','keyframes','seed','fixed_sites','budget'))
    if len(a['intervals'])!=len(b['intervals']):
        raise ValueError('Different number of attempted intervals')
    for x,y in zip(a['intervals'],b['intervals']):
        # Only the number of constraints may change with the coordinate chart.
        same(x,y,('index','start','end','steps','endpoints_sha256','initial_sha256','nx'))
        if SCHEMES[a['configuration_update']].chart==SCHEMES[b['configuration_update']].chart:
            same(x,y,('ng',))


def check_interval(p,keys,folder,plan,row):
    k=row['index']
    endpoints=np.stack([keys[k].q,keys[k+1].q])
    identity=sha256(endpoints.astype('<f8').tobytes()).hexdigest()
    if row['endpoints_sha256']!=identity:
        raise ValueError('Changed endpoints')
    if not row['passed']:
        if not row.get('error') or (folder/f'interval{k}.npz').exists():
            raise ValueError('Ambiguous failed interval')
        return None
    r=load_interval(folder/f'interval{k}.npz',identity)
    check_update(plan,row,r)
    cs=interval_contacts(p,k,keys[k],len(r.dt))
    if (len(r.dt)!=row['steps'] or row['candidates']!=[c.name for c in cs]
            or row['objective']!=r.objective or not np.isfinite(r.objective)
            or row['method']!=r.objective_mode or row['primal']!=r.primal_residual
            or not 0<=r.primal_residual<=2e-6 or (r.dt<=0).any()
            or np.max(abs(r.q[[0,-1]]-endpoints))>2e-5
            or not all(np.isfinite(a).all() for a in (r.q,r.v,r.tau,r.dt,*r.impulses.values()))):
        raise ValueError(f'Invalid saved solution at {k}')
    check=validate_interval(p,r,cs,audit_work=True)
    if not check['passed'] or literal_integration(p,r)!=row['literal']:
        raise ValueError(f'Independent integration check failed at {k}')
    return dict(index=k,work=check['work'],residuals=check['residuals'],
                structure=r.continuation['structure'],literal=row['literal']['residuals'],
                dependent_joint_difference_rad=check['contact_chart']['dependent_joint_midpoint_difference_rad'])


def audit(trials,root):
    plans=[read_json(d/'planning.json') for d in trials]
    base=plans[0]
    task=base['task']
    if (not base['fixed_sites'] or base['seed']!='smooth'
            or base['input_report_sha256']!=digest(root/task/'full'/'result.json')):
        raise ValueError('Unrecognized integration inputs')
    result=dict(task=task,input_report_sha256=base['input_report_sha256'],trials=[])
    reference=None
    with TemporaryDirectory() as td:
        p,keys,*_=load_recorded_plan(root,task,model_directory=Path(td)/'models')
        indices=list(range(len(keys)-1))
        for folder,plan in zip(trials,plans):
            compare_inputs(base,plan)
            rows=plan['intervals']
            if (plan['keyframes']!=len(keys) or [r['index'] for r in rows]!=indices
                    or plan['planned']!=all(r['passed'] for r in rows)):
                raise ValueError('Incomplete or inconsistent attempt')
            stats=dict(backend=plan['backend'],update=plan['configuration_update'],
                       passed_indices=[r['index'] for r in rows if r['passed']],
                       execution_passed=None,objective=None,intervals=[])
            for name in ('total_cpu_s','total_wall_s'):
                stats[name]=sum(r[name] for r in rows)
                if stats[name]!=plan[name] or not np.isfinite(stats[name]):
                    raise ValueError('Invalid total time')
            for row in rows:
                checked=check_interval(p,keys,folder,plan,row)
                if checked:
                    stats['intervals'].append(checked)
            result['trials'].append(stats)
            if not plan['planned']:
                if 'objective' in plan or (folder/'replay'/'result.json').exists():
                    raise ValueError('Partial sequence reported as complete')
                continue
            stats['objective']=sum(r['objective'] for r in rows)
            if stats['objective']!=plan['objective']:
                raise ValueError('Invalid sequence cost')
            details=stats['intervals']
            stats['work']={k:(max if k.startswith('max_') else sum)(c['work'][k] for c in details)
                           for k in details[0]['work']}
            stats['max_residuals']={k:max(c['residuals'].get(k,0.) for c in details)
                                    for k in sorted(set().union(*(c['residuals'] for c in details)))}
            stats['literal_passed']=sum(r['literal']['passed'] for r in rows)
            report,state=native(folder,task,plan['backend'],plan,archive_root=root)
            expected=dict(fresh_indices=indices,archived_indices=[],full_reoptimization=True,
                          input_report_sha256=base['input_report_sha256'])
            if report['scope']!=expected or read_json(folder/'replay'/'input.json')['scope']!=expected:
                raise ValueError('Unexpected archived interval')
            if reference is not None:
                same(reference,report['native'],('case_id','scene_sha256','engine_version',
                     'timestep','controller_configuration','compiled_model_sha256'))
            else:
                reference=report['native']
                initial=state
            if not np.allclose(initial,state,rtol=0,atol=2e-5):
                raise ValueError('Unmatched initial state')
            stats['max_initial_delta']=float(np.max(abs(initial-state)))
            for field in ('execution_passed','execution_sha256','native','object_tracking',
                          'task_metrics','duration_s','maintained_contact_fraction',
                          'jaw_force','effort_limit_events','minimum_actuator_margin_Nm'):
                stats[field]=report[field]
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('trials',type=Path,nargs='+')
    args=parser.parse_args()
    write_json(args.output,audit(args.trials,args.root))
