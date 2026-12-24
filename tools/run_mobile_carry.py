"""Optimize the driving segment and execute the complete panel transfer."""
from argparse import ArgumentParser, BooleanOptionalAction
import json
from pathlib import Path
from contact_transfer.mobile_panel import MobileCase, plan_mobile, run_mobile, save_mobile_plan
from contact_transfer.mobile_carry import optimize_carry


def main():
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--output', type=Path, required=True)
    cli.add_argument('--config', type=Path, default=Path('configs/mobile-carry.json'))
    cli.add_argument('--plan-only', action='store_true')
    cli.add_argument('--point-admittance',action=BooleanOptionalAction,default=True,
                     help='Track knot loads with measured point-force feedback (default on)')
    cli.add_argument('--seed-only', action='store_true',
                     help='Use the original carry under the same point friction for comparison')
    cli.add_argument('--guard-protocol',type=Path,help='JSON containing the guarded control block')
    cli.add_argument('--reserve',type=Path,help='Planner tracking reserve for the whole-body drive')
    args=cli.parse_args()
    if args.guard_protocol and not args.point_admittance:
        cli.error('Guard requires point admittance')
    if args.reserve and args.seed_only:
        cli.error('Reserve requires drive optimization')
    out=args.output
    out.mkdir(exist_ok=False, parents=True)
    case=MobileCase.load(shared_tool_directory=out)
    case.data['native_point_mu']=case.data['optimization']['point_mu']
    print('Planning the handover, carry seed and placement',flush=True)
    seed=plan_mobile(case)
    plan=seed
    if not args.seed_only:
        print('Optimizing drive, torso, arms and reactions',flush=True)
        config=json.loads(args.config.read_text())
        if args.reserve:
            config['tracking_reserve']=json.loads(args.reserve.read_text())
        plan=optimize_carry(seed,config)
        print(plan.drive.audit,flush=True)
        (out/'drive.json').write_text(json.dumps(plan.drive.audit,indent=2,allow_nan=False)+'\n')
    if args.plan_only:
        save_mobile_plan(out,plan)
        return True
    def progress(stage, **data):
        print(stage,data,flush=True)
    control=json.loads(args.guard_protocol.read_text())['control'] if args.guard_protocol else {}
    report=run_mobile(out,plan=plan,shared_tool=True,progress=progress,
                      point_admittance=args.point_admittance,**control)[2]
    print('Execution',report['execution_passed'],flush=True)
    return report['execution_passed']


if __name__=='__main__':
    raise SystemExit(0 if main() else 1)
