"""Fresh optional-support lift trials using the shared trajectory solver."""
import argparse
from pathlib import Path
import json
from contact_transfer.transfer_lift import setup, optimize_lift
from contact_transfer.optimization import INTERVAL_BACKENDS


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--support',choices=('panda','rb5'),required=True)
    parser.add_argument('--backend',choices=[m for m in INTERVAL_BACKENDS if m!='inherit'],required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--config',type=Path,default=Path('configs/transfer-lift.json'))
    parser.add_argument('--strict-pmi', action='store_true',
                        help='Use centered mass-root PMI with strict convergence and implicit derivatives')
    parser.add_argument('--shared-tool', action='store_true')
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    config=json.loads(args.config.read_text())
    if args.shared_tool:
        config['shared_tool']=True
    if args.strict_pmi:
        import casadi as ca
        ca.GlobalOptions.setMaxNumDir(16)
    p=setup(args.output,args.support,config)
    plan=optimize_lift(p,args.backend,args.output,strict_pmi=args.strict_pmi)
    if not plan['planned']:
        raise SystemExit(1)
