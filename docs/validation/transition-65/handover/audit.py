"""Rebuild the paired lift summary from native executions. Run from repo root."""
from argparse import ArgumentParser
import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from contact_transfer.full_recording import write_json
from contact_transfer.robot import Robot
from contact_transfer.spherical_tool import specification
from report_sequences import check_pair, digest, native, same, validate_trial


def external_effort(replay, plan, result):
    path = replay / 'external-support.urdf'
    if digest(path) != plan['support_tools'][1]['prepared_urdf_sha256']:
        raise ValueError('External arm does not match the planner')
    robot = Robot(path)
    with np.load(replay / 'execution.npz', allow_pickle=False) as trace:
        meta = json.loads(str(trace['metadata_json']))
        if meta['joint_names'][-robot.n:] != ['panda_' + n for n in robot.joint_names]:
            raise ValueError('Unexpected external joint layout')
        effort = abs(trace['torque'][:, -robot.n:])
        start = trace['time'][:-1]
    if (len(effort) != len(start) or not np.isfinite(effort).all()
            or not np.array_equal(effort.max(axis=0), result['support_peak_Nm'])):
        raise ValueError('Bad effort record')
    bounds = robot.effort
    hits = effort >= bounds - 1e-9
    return dict(names=robot.joint_names, samples=len(effort),
                recorded_limit_Nm=bounds, maximum_Nm=effort.max(axis=0),
                at_limit_samples=hits.sum(axis=0),
                at_limit_from_2s=hits[start >= 2].sum(axis=0),
                first_at_limit_s=[float(start[h][0]) if h.any() else None for h in hits.T],
                last_at_limit_s=[float(start[h][-1]) if h.any() else None for h in hits.T])


def loaded_support(folder, replay, result):
    """Resolve the 2 to 6 second retention window into its eight planning cells."""
    with np.load(folder / 'interval1.npz', allow_pickle=False) as plan:
        if not np.allclose(plan['dt'], np.full(8, .5), atol=1e-10, rtol=0):
            raise ValueError('Unexpected support grid')
        normal = plan['impulse_under_left'][:, -1] / plan['dt']
    with np.load(replay / 'execution.npz', allow_pickle=False) as trace:
        pairs = trace['contact_pair']
        support = (np.char.startswith(pairs, 'panda_tool_collision_').any(axis=1)
                   & (pairs == 'panel_collision_0').any(axis=1)
                   & (np.linalg.norm(trace['contact_wrench'][:, 3:], axis=1) >= .001))
        active = np.zeros(len(trace['time']), dtype=bool)
        active[np.rint(trace['contact_time'][support] / result['timestep']).astype(int)] = True
        loaded = active[(trace['time'] >= 2.) & (trace['time'] < 6.)]
    if loaded.mean() != result['loaded_contact_fractions'][-1]:
        raise ValueError('Recorded loaded contact fraction does not match native forces')
    return dict(start_s=np.arange(2., 6., .5), planned_normal_N=normal,
                observed_fraction=loaded.reshape(8, -1).mean(axis=1))


def compare(root, case, tau=.4, extra=()):
    rows = {}
    from replay_lift import assemble, setup
    for solver in ('ci-ddp', 'ipopt', *extra):
        folder = root / f'{case}-{solver}'
        replay = folder / ('replay' if tau == .4 else f't{tau}')
        plan = validate_trial(folder, case, solver)
        if (not plan['config']['shared_tool'] or len(plan['support_tools']) != 2
                or any(p['urdf_sha256'] != specification()['urdf_sha256']
                       for p in plan['support_tools'])):
            raise ValueError('Different support model')
        result, initial = native(folder, case, solver, plan, 'admittance',
                                 material=True, run_folder=replay, admittance_time_constant_s=tau)
        with TemporaryDirectory() as tmp:
            p = setup(Path(tmp),'rb5' if case=='mix' else 'panda',plan['config'])
            command = assemble(p,folder,plan)
            identifier = sha256(command.q.tobytes()+command.v.tobytes()+command.reactions.tobytes())
            if identifier.hexdigest() != result['plan_id']:
                raise ValueError('Trace does not match the optimized handover')
        if tau != .4:
            original = json.loads((folder / 'replay/result.json').read_text())
            same(original, result, ('case_id', 'plan_id', 'initial_pose_sha256',
                 'scene_sha256', 'compiled_model_sha256', 'engine_version', 'timestep',
                 'actuator_modes', 'control', 'native_point_mu'))
        if solver == 'ci-ddp':
            first_plan, first_result, first_state = plan, result, initial
        else:
            check_pair(first_plan, plan)
            same(first_plan, plan, ('config', 'support_tools', 'budget'))
            same(first_result, result, ('case_id', 'scene_sha256', 'compiled_model_sha256',
                 'timestep', 'engine_version', 'actuator_modes',
                 'control', 'native_point_mu'))
            # The NLPs reconstruct the same fixed joint endpoint up to roundoff.
            # Each individual trace hash is checked in native() before this test.
            if not np.allclose(first_state, initial, atol=1e-14, rtol=0):
                raise ValueError('Different initial states')
        rows[solver] = dict(objective=plan['objective'], total_cpu_s=plan['total_cpu_s'],
                            solver_cpu_s=plan['solver_cpu_s'], plan_id=result['plan_id'],
                            initial_max_abs_delta=float(np.max(abs(first_state-initial))),
                            execution_sha256=result['execution_sha256'],
                            final_error_m_rad=result['keyframe_errors_m_rad'][-1],
                            external_loaded_fraction=result['loaded_contact_fractions'][-1],
                            fixed_mode_support=loaded_support(folder, replay, result),
                            grip_moment_excess_Nm=result['envelopes']['edge_grip']['peak_moment_violation_Nm'],
                            passed=result['execution_passed'],
                            external_effort=external_effort(replay, plan, result))
    return rows


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('root', type=Path)
    cli.add_argument('output', type=Path)
    cli.add_argument('--sensitivity', action='store_true')
    cli.add_argument('--extra', nargs='*', default=())
    args = cli.parse_args()
    if args.sensitivity:
        write_json(args.output, {f'{tau}': {c: compare(args.root, c, tau, args.extra) for c in ('mix', 'rby')}
                                 for tau in (.2, .4, .8)})
    else:
        write_json(args.output, {c: compare(args.root, c, extra=args.extra) for c in ('mix', 'rby')})
