"""Run strict matched PMI comparisons, with optional shared CITO initialization.

The numerical experiment is specified separately from the contact model. Every
batch is solved from a fresh process. Only validated full plans reach MuJoCo.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys

from audit_pmi_dwell import audit, paired_dwell, predictor_cost
from audit_pmi_tasks import check_plans, write_intervals
from collect_pmi_sequence import assemble
from contact_transfer.full_recording import write_json
from report_sequences import CASES, read_json

METHODS = ('ci-ddp-merit', 'ipopt')
PROTOCOL = Path('docs/validation/pmi-strict/protocol.json')


def validate_protocol(task, config):
    groups = config['batches']
    dwell = config['dwell']
    if (not dwell or len(dwell) != len(set(dwell))
            or sorted(k for group in groups for k in group['indices']) != list(range(CASES[task]))
            or not set(dwell) <= set(range(CASES[task]))):
        raise ValueError('Invalid batch coverage')
    for group in groups:
        if not group['indices']:
            raise ValueError('Empty batch')
        if 'ipopt_predictor_iterations' in group:
            cap = group['ipopt_predictor_iterations']
            if (type(cap) is not int or not 0 < cap < 240 or 'predictor' in group
                    or group.get('small_barrier') or set(dwell).intersection(group['indices'])):
                raise ValueError('Invalid independent IPOPT predictor')
        if 'predictor' in group and (group['predictor'] not in METHODS
                or set(dwell).intersection(group['indices'])):
            raise ValueError('Invalid shared initialization')


def sequence_args(task, method, path, *, indices, policy='compact', work_form='direct',
            integration_scale=1., tight_work=False, small_barrier=False, analytic_work=False,
            iterations=240, seed_directory=None, ipopt_predictor_iterations=0):
    cmd = ['--matched-pmi','--strict','--verbose','--budget','420',
           '--derivatives','implicit-sx','--update','contact_pmi_scc_centered',
           '--task',task,'--backend',method,'--output',str(path),'--policy',policy,
           '--motion-iterations',str(iterations),'--work-form',work_form,
           '--integration-scale',str(integration_scale),'--indices',*map(str, indices)]
    if ipopt_predictor_iterations and method == 'ipopt':
        cmd.extend(['--ipopt-predictor-iterations', str(ipopt_predictor_iterations)])
    if tight_work:
        cmd.append('--tight-work')
    if analytic_work:
        cmd.append('--analytic-work')
    if small_barrier:
        cmd.append('--small-barrier')
    if seed_directory:
        cmd.extend(['--seed-directory',str(seed_directory)])
    return cmd


def command(task, method, path, **kwargs):
    return [sys.executable, '-u', str(Path(__file__).with_name('benchmark_sequence.py')),
            *sequence_args(task, method, path, **kwargs)]


def run(cmd, path):
    path.parent.mkdir(exist_ok=True, parents=True)
    print('Running', path, flush=True)
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', OMP_NUM_THREADS='1')
    with path.with_suffix('.log').open('x') as log:
        subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)


def benchmark(task, config, output, *, plan_only=False):
    validate_protocol(task, config)
    output.mkdir(parents=True, exist_ok=False)
    write_json(output/'protocol.json',{task:config})
    parts = {m:[] for m in METHODS}
    for number, group in enumerate(config['batches']):
        args = group.copy()
        predictor = args.pop('predictor', None)
        limit = args.pop('predictor_iterations', 240)
        if predictor:
            seed = output/'predictors'/str(number)
            profile = dict(args, small_barrier=False, iterations=limit)
            run(command(task,predictor,seed,**profile),seed)
            args['seed_directory'] = seed
        for method in METHODS:
            path = output/'batches'/method/str(number)
            run(command(task,method,path,**args),path)
            parts[method].append(path)
    for method in METHODS:
        dwell = output/'dwell'/method
        run(command(task,method,dwell,indices=config['dwell'],policy='auto'),dwell)
        assemble(parts[method],output/'after'/method)
        assemble(parts[method],output/'before'/method,dwell=dwell)
    for label in ('before','after'):
        root = output/label
        check_plans(*(read_json(root/m/'planning.json') for m in METHODS))
        write_intervals(output/f'{label}.csv',*(root/m for m in METHODS))
    for method in METHODS:
        paired_dwell(output/'before'/method,output/'after'/method)
        predictor_cost(read_json(output/'after'/method/'planning.json'),output/'predictors')
    if plan_only:
        return
    from replay_sequence import DEFAULT_ROOT, replay
    for label in ('before','after'):
        for method in METHODS:
            path = output/label/method
            replay(DEFAULT_ROOT,path,path/'replay',torque_integration='pmi_root_eigen',
                   release_duration_s=.12)
    write_json(output/'summary.json',audit(output/'before',output/'after',task,predictors=output/'predictors'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',choices=('panel','box','assembly'),required=True)
    parser.add_argument('--protocol',type=Path,default=PROTOCOL)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--plan-only',action='store_true')
    args = parser.parse_args()
    benchmark(args.task,read_json(args.protocol)[args.task],args.output,plan_only=args.plan_only)
