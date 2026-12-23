"""Compare two complete, matched PMI replays. Reject mixed or partial sequences."""
import argparse
import csv
from pathlib import Path

import numpy as np

from collect_pmi_sequence import FIELDS, COMPARABLE, TIMERS
from contact_transfer.full_recording import load_interval, write_json
from replay_sequence import check_update
from report_sequences import CASES, check_pair, digest, native, read_json, same


def check_plans(a, b):
    same(a, b, [f for f in FIELDS if f != 'backend'])
    if a.get('strict') != b.get('strict'):
        raise ValueError('Unmatched stopping criteria')
    check_pair(a, b)
    for x, y in zip(a['intervals'], b['intervals'], strict=True):
        # The original seeds must match even on rejected attempts. Lifting
        # work adds variables, so also compare the two new primal vectors.
        same((x['failed_attempts'] or [x])[0], (y['failed_attempts'] or [y])[0], COMPARABLE)
        for key in ('work_form', 'integration_scale', 'acceptable_dual',
                    'solve_tolerance', 'derivative_mode', 'tight_work', 'seed_file_sha256',
                    'small_barrier', 'analytic_work', 'dwell_block_sizes'):
            if x.get(key) != y.get(key):
                raise ValueError(f'Unmatched {key} at {x["index"]}')
        # A larger cap on one side is immaterial only if the other solve
        # already terminated within its smaller cap.
        for item in (x, y):
            if sum(item['iterations']) > item['max_iterations']:
                raise ValueError('Invalid iteration count')


def audit_trial(folder, task, method, *, traces=True):
    plan = read_json(folder / 'planning.json')
    rows = plan['intervals']
    indices = list(range(CASES[task]))
    if (not plan['planned'] or plan['task'] != task or plan['backend'] != method
            or plan['configuration_update'] != 'contact_pmi_scc_centered'
            or plan['tolerance'] != 1e-6 or plan['acceptance'] != 2e-6
            or plan['seed'] != 'archived_motion' or plan['derivatives'] != 'implicit-sx'
            or plan['keyframes'] != len(indices)+1 or [r['index'] for r in rows] != indices):
        raise ValueError('Wrong or incomplete PMI plan')
    hashes, failures = {}, []
    for row in rows:
        k = row['index']
        path = folder / f'interval{k}.npz'
        result = load_interval(path, row['endpoints_sha256'])
        check_update(plan, row, result)
        hashes[str(k)] = digest(path)
        audit = row['independent']
        if ('acceptable_dual' in row and (row['acceptable_dual'] != 1.e-3
                or not np.isfinite(row['dual']) or row['dual'] > row['acceptable_dual'])):
            raise ValueError('Invalid acceptable termination')
        if (not row['passed'] or not audit['passed'] or row['solution_sha256'] != hashes[str(k)]
                or result.objective != row['objective'] or result.primal_residual != row['primal']
                or result.primal_residual > plan['acceptance'] or len(result.dt) != row['steps']
                or result.continuation['motion_iterations'] != row['iterations']
                or not np.isfinite(list(audit['residuals'].values())).all()
                or max(audit['residuals'].values()) > 2e-5):
            raise ValueError(f'Unverified interval {k}')
        for attempt in row['failed_attempts']:
            same(attempt, row, COMPARABLE[:6])
            if attempt['passed']:
                raise ValueError('Unexpected successful retry source')
            failures.append(attempt)
    if plan['objective'] != sum(row['objective'] for row in rows):
        raise ValueError('Invalid objective')
    for timer in TIMERS:
        if any(not np.isfinite(r[timer]) or r[timer] < 0 for r in rows+failures):
            raise ValueError('Invalid time')
        if (plan['accepted_times'][timer] != sum(row[timer] for row in rows)
                or plan[timer] != sum(row[timer] for row in rows+failures)):
            raise ValueError(f'Unaccounted {timer}')
    inp = read_json(folder/'replay/input.json')
    report = read_json(folder/'replay/result.json')
    if traces:
        report, _ = native(folder, task, method, plan)
    same(report['native'], inp, ('case_id', 'plan_id'))
    scope = report['scope']
    controller = report['native']['controller_configuration']
    if (inp['scope'] != scope or inp['task'] != task or inp['backend'] != method
            or not scope['full_reoptimization'] or scope['fresh_indices'] != indices
            or scope['archived_indices'] or scope['interval_sha256'] != hashes
            or scope['input_report_sha256'] != plan['input_report_sha256']
            or controller['mode'] != 'hybrid_feedback' or report['native']['timestep'] != .001
            or controller['torque_integration'] != 'pmi_root_eigen'
            or controller['pmi_arms'] != [0,1,2] or controller['release_duration_s'] != .12
            or report['engine'] != 'mujoco' or not report['native']['contacts_enabled']
            or report['passive_objects'] != dict(object_equality_constraints_used=0,
                 object_actuators=0, free_object_roots=2 if task=='assembly' else 1,
                 object_pose_prescribed=False, attachments=[], external_disturbances=[])):
        raise ValueError('Unexpected replay scope, controller or object constraints')
    return plan, report


def compare(first, second, task, *, traces=True):
    summary = {}
    for method, folder in [('ci-ddp-merit', first), ('ipopt', second)]:
        plan, report = audit_trial(folder, task, method, traces=traces)
        if summary:
            check_plans(previous, plan)
            same(first_native, report['native'], ('case_id','initial_pose_sha256','timestep',
                 'engine_version','controller_configuration','compiled_model_sha256'))
        else:
            previous, first_native = plan, report['native']
        rows = plan['intervals']
        initial = [(row['failed_attempts'] or [row])[0] for row in rows]
        summary[method] = dict(initial_passed=sum(r['passed'] for r in initial),
            initial_times={key:sum(r[key] for r in initial) for key in TIMERS},
            accepted_times=plan['accepted_times'], charged_times={key:plan[key] for key in TIMERS},
            objective=plan['objective'], execution_passed=report['execution_passed'],
            task_metrics=report['task_metrics'], trace_sha256=report.get('execution_sha256'))
    return summary


def write_intervals(output, first, second):
    rows = []
    for folder in (first, second):
        plan = read_json(folder/'planning.json')
        for row in plan['intervals']:
            initial = (row['failed_attempts'] or [row])[0]
            residuals = row['independent']['residuals']
            rows.append(dict(task=plan['task'], backend=plan['backend'], index=row['index'],
                steps=row['steps'], formulation=row['structure']['formulation'],
                method=row['method'], initial_passed=initial['passed'],
                initial_cpu_s=initial['total_cpu_s'], work_form=row.get('work_form','direct'),
                integration_scale=row.get('integration_scale',1.), iterations=sum(row['iterations']),
                accepted_cpu_s=row['total_cpu_s'], accepted_wall_s=row['total_wall_s'],
                solver_cpu_s=row['solver_cpu_s'], objective=row['objective'],
                primal=row['primal'], momentum=residuals['momentum'],
                projection_Ns=residuals.get('scc_projection_Ns'),
                work_balance_J=residuals.get('work_balance_J')))
    with output.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda r:(r['index'],r['backend'])))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', required=True, choices=('panel','box','assembly'))
    parser.add_argument('--ddp', required=True, type=Path)
    parser.add_argument('--ipopt', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--intervals', type=Path)
    args = parser.parse_args()
    write_json(args.output, compare(args.ddp, args.ipopt, args.task))
    if args.intervals:
        write_intervals(args.intervals, args.ddp, args.ipopt)
