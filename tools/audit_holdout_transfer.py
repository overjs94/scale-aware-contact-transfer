"""Rescore the full mobile drive and verify disturbed Panda commands and efforts."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from audit_mobile_carry import audit
from benchmark_lift_holdout import ROOT
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_assessment import effort_limit_events
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.paper_execution import CoupledEpisode
from contact_transfer.robot import Robot
from replay_sequence import DEFAULT_ROOT, dwell_pulses, load_recorded_plan
from report_sequences import CASES, native, read_json, same


def audit_task(task, run):
    backend='ci-ddp-merit'
    folder=ROOT.parent/'pmi-strict/data'/task/'after'/backend
    plan=read_json(folder/'planning.json')
    nominal=read_json(folder/'replay/result.json')
    if not plan['planned'] or len(plan['intervals'])!=CASES[task]:
        raise ValueError('Partial trajectory')
    with TemporaryDirectory() as tmp:
        p,keys,*_=load_recorded_plan(DEFAULT_ROOT,task,model_directory=Path(tmp))
        trajectories=[load_interval(folder/f'interval{i}.npz',r['endpoints_sha256'])
                      for i,r in enumerate(plan['intervals'])]
        episode=CoupledEpisode(p,keys,trajectories)
        pulses=dwell_pulses(episode,[1.,-2.,1.])
        expected=json.loads(json.dumps([x.to_dict() for x in pulses]))
        efforts=np.concatenate([Robot(r.path,base_pose=r.base_pose).effort for r in p.robots])
        policy=p.task_definition.configuration.disturbance
        treatment=dict(direction=[1.,-2.,1.],rho=float(keys[0].rho),
                       fraction=policy.validation_fraction,pulses=expected)
    result,_=native(folder,task,backend,plan,run_folder=run,expected_disturbances=expected)
    same(nominal['native'],result['native'],nominal['native'].keys())
    same(nominal['scope'],result['scope'],nominal['scope'].keys())
    same(nominal,result,('duration_s','controller','arm_reaction_feedforward','arm_force_selection'))
    same(read_json(folder/'replay/input.json'),read_json(run/'input.json'),
         ('structure','case_id','plan_id','scope','release_duration_s'))
    trace=ExecutionTrace.load(run/'native/execution.npz')
    same(result['passive_objects'],trace.metadata,result['passive_objects'].keys())
    if (result['scope']['dwell_test']!=treatment or not result['scope']['full_reoptimization']
            or result['scope']['archived_indices'] or abs(trace.time[0])>1e-10
            or abs(trace.time[-1]-episode.duration)>1.e-8 or nominal['passive_objects']['external_disturbances']):
        raise ValueError('Mismatched dwell test or duration')
    events=effort_limit_events(trace.time,trace.torque,trace.metadata['joint_names'],efforts)
    active=efforts>0.
    margin=float(np.min(efforts[active]-abs(trace.torque[:,active])))
    if events!=result['effort_limit_events'] or margin!=result['minimum_actuator_margin_Nm']:
        raise ValueError('Mismatched effort report')
    return dict(task=task,backend=backend,intervals=len(trajectories),duration_s=result['duration_s'],
                execution_sha256=result['execution_sha256'],plan_id=result['native']['plan_id'],
                nominal_passed=nominal['execution_passed'],execution_passed=result['execution_passed'],
                minimum_contact_fraction=min(v for v in result['maintained_contact_fraction'].values()
                                             if v is not None),
                actuator_limit_samples=sum(x['samples'] for x in events),min_actuator_margin_Nm=margin,
                dwell=treatment)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--case',choices=('mobile','panel','box','assembly'),required=True)
    args=parser.parse_args()
    if args.case=='mobile':
        row=audit(args.run,coupled=True,feedback=True,control=read_json(ROOT/'protocol.json')['control'],
                  reserve=read_json(ROOT/'reserve.json'))
    else:
        row=audit_task(args.case,args.run)
    write_json(args.run/'audit.json',row)


if __name__=='__main__':
    main()
