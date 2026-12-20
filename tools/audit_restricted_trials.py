"""Compare independently checked transition trials, retaining solver failures."""
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from contact_transfer.full_recording import load_interval, write_json
from report_sequences import digest, read_json, same


def compare(folders):
    rows = []
    reference = None
    expected = None
    native = None
    for folder in folders:
        plan = read_json(folder/'planning.json')
        if len(plan['intervals']) != 1 or plan['policy'] != 'transcribe':
            raise ValueError('Expected one fresh uncondensed interval per trial')
        row, = plan['intervals']
        common = {name:plan[name] for name in
                  ('task','seed','policy','budget','input_report_sha256','keyframes')}
        common.update({name:row[name] for name in
                       ('index','steps','nx','ng','initial_sha256','endpoints_sha256')})
        if reference is None:
            reference = common
        same(reference, common, reference.keys())
        if row['passed']:
            path = folder/f"interval{row['index']}.npz"
            r = load_interval(path, row['endpoints_sha256'])
            meta = r.continuation
            if (not row['independent']['passed'] or row['structure']['formulation'] != 'restricted_cito'
                    or meta['interval_backend'] != plan['backend']
                    or meta['initial_seed'] != plan['seed'] or row['objective'] != r.objective
                    or r.primal_residual != row['primal'] or len(r.dt) != row['steps']
                    or not np.isfinite([r.objective,r.primal_residual]).all()):
                raise ValueError(f'Invalid transition in {folder}')
            if expected is None:
                expected = {k:row[k] for k in ('method','candidates','structure')}
            same(expected, row, expected.keys())
            row.update(interval_sha256=digest(path), iterations=meta['motion_iterations'])
        data = {k:v for k,v in row.items() if k not in common and k not in ('method','candidates','structure')}
        data.update(trial=folder.name, backend=plan['backend'], execution_passed=None)
        execution = folder/'replay/result.json'
        if execution.exists():
            result = read_json(execution)
            scope = result['scope']
            if (not row['passed'] or scope['fresh_indices'] != [row['index']]
                    or scope['input_report_sha256'] != plan['input_report_sha256']):
                raise ValueError('Unmatched replay')
            if native is None:
                native = result['native']
            same(native, result['native'], ('case_id','scene_sha256','compiled_model_sha256',
                 'controller_configuration','initial_pose_sha256','engine_version','timestep'))
            data.update(execution_passed=result['execution_passed'],scope=scope,
                        task_metrics=result['task_metrics'],plan_id=result['native']['plan_id'])
        rows.append(data)
    return dict(common=reference, successful_formulation=expected, trials=rows)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('folders', type=Path, nargs='+')
    cli.add_argument('--output', type=Path, required=True)
    args = cli.parse_args()
    write_json(args.output, compare(args.folders))
