"""Paired strict docked lift replays under in-margin loads and initial offsets."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
import multiprocessing
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from benchmark_strict_pmi import METHODS
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_validation import numeric_contact
from contact_transfer.generalized_conic import encoding, fixed_generalized_margin
from contact_transfer.generalized_load import GeneralizedTaskLoad
from contact_transfer.perturbations import WrenchPulse
from contact_transfer.transfer_lift import setup, lift_contacts
from replay_lift import assemble, execution_plan_id, run
from report_sequences import check_pair, digest, native, read_json, same
from run_sequence import SUPPORT


class SupportedPoint:
    """Preserve the planner's minimum normal force at every SOCP vertex."""
    kind = 'P'

    def __init__(self, contact):
        self.contact = contact

    def conic_matrices(self):
        B, L, b, cones = encoding(self.contact.capability)
        if len(cones) != 1 or np.any(cones[0][1]):
            raise ValueError('Expected an unshifted Coulomb cone')
        b[1] = -self.contact.maintained_normal_min_N
        return B, L, b, [cones[0][0]]


def frozen_reserve(problem, result, contacts, k):
    """Bound additional world-frame wrench at one centered PMI cell.

    Keep inertia, pose and motion fixed. Eliminate the nominal dynamics using
    the validated impulse/torque solution. Reallocate all reactions at each
    of the 64 vertices, retaining support floors and the gripper reserve.
    """
    sys = problem.system
    if result.configuration_update != 'contact_pmi_scc_centered':
        raise ValueError('Expected a centered PMI interval')
    h = result.dt[k]
    q = (result.q[k]+result.q[k+1])/2
    v = (result.v[k]+result.v[k+1])/2
    q[sys.object_q] = problem.case.panel.integrate(result.q[k, sys.object_q], h*v[sys.object_v]/2)
    load = problem.task_load(q[sys.object_q])
    torque = result.tau[k].copy()
    nominal = np.zeros_like(load.nominal)
    maps, torques, caps = [], [], []
    for c in contacts:
        point = c.capability.kind == 'P'
        if k not in (c.sticking_steps if point else c.attached_steps):
            raise ValueError('Disturbance requires maintained contact')
        J = numeric_contact(problem, c, q)[1]
        # J is agent minus object. A positive wrench is object-on-agent.
        X = np.c_[np.zeros((sys.nv, 3)), J.T] if point else J.T
        maps.append(-X[sys.object_v])
        torques.append(np.asarray(sys.B).T @ X)
        caps.append(SupportedPoint(c) if point else c.capability)
        f = result.impulses[c.name][k]/h
        w = np.r_[np.zeros(3), f] if point else f
        torque += torques[-1] @ w
        nominal += maps[-1] @ w
    task = GeneralizedTaskLoad(nominal, load.E, load.D)
    sol = fixed_generalized_margin(maps, task, caps, torque_gravity=torque,
                                    torque_maps=torques, effort=sys.effort)
    if not sol['certificate'] or not np.isfinite(sol['rho']) or sol['rho'] <= 0:
        raise ValueError('Uncertified frozen load capacity')
    return dict(cell=k, vertices=len(task.vertices), scale=np.diag(task.D).tolist(),
                **{key:sol[key] for key in ('rho', 'status', 'backend', 'primal_residual')})


def prepare(folder, support):
    plan = read_json(folder/'planning.json')
    if not plan.get('strict') or not plan['config'].get('shared_tool'):
        raise ValueError('Strict PMI with the shared spherical tools required')
    with TemporaryDirectory() as directory:
        problem = setup(Path(directory), support, plan['config'])
        mobile = assemble(problem, folder, plan)
        if (plan['support'] != problem.case.data.get('fixed_support', {}).get('model', 'Panda')
                or plan['support_tools'] != [problem.case.data[k] for k in
                                           ('mobile_support_tool','external_support_tool')]):
            raise ValueError('Unmatched embodiment')
        plan['execution_plan_id'] = execution_plan_id(mobile)
        plan['support_effort'] = problem.case.panda.effort
        if (plan['objective'] != sum(row['objective'] for row in plan['intervals'])
                or plan['total_cpu_s'] != sum(row['total_cpu_s'] for row in plan['intervals'])):
            raise ValueError('Invalid handover total')
        row = plan['intervals'][1]
        result = load_interval(folder/'interval1.npz',row['initial_sha256'])
        contacts = lift_contacts(problem, 1, len(result.dt))
        reserves = [frozen_reserve(problem, result, contacts, k) for k in range(len(result.dt))]
        start = mobile.times[plan['config']['steps'][0]]
        stop = start + result.dt.sum()
    return plan, reserves, (float(start), float(stop))


def scenarios(reserves, window, fraction=.5, offset=.001, duration=.5):
    if (not 0 < fraction < 1 or not np.isfinite(offset) or offset <= 0
            or not 0 < duration <= window[1]-window[0]):
        raise ValueError('Invalid handover comparison')
    bound = min(r['rho']*r['scale'][4] for group in reserves for r in group)
    if not np.isfinite(bound) or bound <= 0:
        raise ValueError('Expected a positive world Y bound')
    start = (sum(window)-duration)/2
    cases = {}
    for sign, name in ((1,'positive'), (-1,'negative')):
        pulse = WrenchPulse('panel', start, duration, (0., sign*bound*fraction, 0.))
        cases['pulse_'+name] = dict(disturbances=[pulse])
        cases['offset_'+name] = dict(initial_translation_offsets={'panel':[0., sign*offset, 0.]})
    return bound, cases


def protocol(root, case):
    records, reserves, windows = {}, {}, {}
    for method in METHODS:
        folder = root/f'{SUPPORT[case]}-{method}'
        plan, reserves[method], windows[method] = prepare(folder, SUPPORT[case])
        if plan['backend'] != method:
            raise ValueError('Mismatched method')
        records[method] = plan
    a,b = records.values()
    check_pair(a,b)
    same(a,b,('budget','config','support_tools','configuration_update','max_iterations'))
    window, other = windows.values()
    if window != other:
        raise ValueError('Mismatched loaded window')
    bound, cases = scenarios(reserves.values(), window)
    return records, dict(case=case, window_s=window, bounds=reserves,
                         common_y_bound_N=bound, fraction=.5, offset_m=.001), cases


def replay_case(job):
    folder, path, config, kwargs = job
    print(path.parent.name, path.name, flush=True)
    return run(folder, path, config, control='admittance', match_point_mu=True, **kwargs)


def benchmark(root, case, output, methods=METHODS, workers=1, *, seconds=.4):
    records, config, cases = protocol(root, case)
    if not np.isfinite(seconds) or seconds <= 0 or workers < 1:
        raise ValueError('Expected positive time constant and worker count')
    if seconds != .4:
        cases = {'nominal':{}, **cases}
    jobs = []
    for method in methods:
        folder = root/f'{SUPPORT[case]}-{method}'
        out = output/method
        out.mkdir(parents=True, exist_ok=False)
        write_json(out/'protocol.json',dict(config, admittance_time_constant_s=seconds))
        for label, kwargs in cases.items():
            jobs.append((folder, out/label, records[method]['config'],
                         dict(kwargs, admittance_time_constant_s=seconds)))
    if workers == 1:
        return [replay_case(job) for job in jobs]
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        return list(pool.map(replay_case, jobs))



def evaluate(root, case, output, *, seconds=.4):
    """Require paired physical traces with only the intended perturbation changed."""
    records, config, cases = protocol(root, case)
    trials = {}
    for method in METHODS:
        plan = records[method]
        folder = root/f'{SUPPORT[case]}-{method}'
        saved = read_json(output/method/'protocol.json')
        if (saved.get('admittance_time_constant_s',.4) != seconds
                or saved['case'] != case or saved['window_s'] != list(config['window_s'])
                or not np.isclose(saved['common_y_bound_N'], config['common_y_bound_N'], rtol=1.e-9)):
            raise ValueError('Different disturbance protocol')
        nominal = folder/'replay' if seconds == .4 else output/method/'nominal'
        paths = {'nominal':nominal, **{k:output/method/k for k in cases}}
        trials[method] = {}
        for label, path in paths.items():
            result, initial = native(folder, case, method, plan, control='admittance', material=True,
                                     run_folder=path, admittance_time_constant_s=seconds)
            sample = cases.get(label, {})
            offsets = sample.get('initial_translation_offsets', {})
            pulses = sample.get('disturbances', [])
            with np.load(path/'execution.npz', allow_pickle=False) as trace:
                meta = json.loads(str(trace['metadata_json']))
                support = np.asarray(plan['support_effort'])
                measured = np.abs(trace['torque'][:, -len(support):])
                active = np.isclose(measured, support, rtol=0., atol=1.e-7)
                if (measured > support+1.e-6).any():
                    raise ValueError('Effort bound exceeded')
                start_time = config['window_s'][0]
                counts = active.sum(axis=0).tolist()
                loaded = active[trace['time'][:-1] >= start_time].sum(axis=0).tolist()
                if (meta['plan_id'] != plan['execution_plan_id']
                        or meta.get('initial_translation_offsets_world_m', {}) != offsets
                        or meta.get('external_disturbances', []) != result.get('external_disturbances', [])
                        or result.get('initial_translation_offsets_world_m', {}) != offsets
                        or meta['support_tools'] != plan['support_tools']
                        or result['timestep'] != .001 or meta['object_names'] != ['panel','rby_urdf_base']):
                    raise ValueError('Mismatched replay inputs')
            applied = result.get('external_disturbances', [])
            if len(applied) != len(pulses):
                raise ValueError('Incorrect pulse count')
            for pulse, actual in zip(pulses, applied):
                expected = json.loads(json.dumps(pulse.to_dict()))
                for key in ('force_world_N', 'linear_impulse_Ns'):
                    np.testing.assert_allclose(expected.pop(key), actual[key], rtol=1.e-9, atol=0.)
                same(expected, actual, expected.keys())
            if label == 'nominal':
                baseline, start = result, initial
            else:
                same(baseline, result, ('plan_id', 'case_id', 'compiled_model_sha256', 'actuator_modes',
                                        'admittance_time_constant_s', 'native_point_mu', 'engine_version'))
                target = start.copy()
                target[-14:-11] += offsets.get('panel', [0.,0.,0.])
                np.testing.assert_allclose(initial, target, atol=1.e-12, rtol=0.)
            trials[method][label] = dict(passed=result['execution_passed'],
                final_error_m=result['keyframe_errors_m_rad'][-1][0],
                loaded_fraction=min(result['loaded_contact_fractions']),
                support_limit_samples=counts, support_limit_samples_after_settling=loaded,
                plan_id=result['plan_id'], initial_pose_sha256=result['initial_pose_sha256'],
                model=result['compiled_model_sha256'], trace=result['execution_sha256'])
    for label in trials[METHODS[0]]:
        same(*(trials[m][label] for m in METHODS), ('initial_pose_sha256','model'))
    return dict(protocol=config, admittance_time_constant_s=seconds, trials=trials, plans={m:dict(objective=p['objective'],
        total_cpu_s=p['total_cpu_s'], intervals=[digest(root/f'{SUPPORT[case]}-{m}'/f'interval{k}.npz')
                                                 for k in range(len(p['intervals']))])
        for m,p in records.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',choices=SUPPORT,required=True)
    parser.add_argument('--method',choices=METHODS)
    parser.add_argument('--seconds',type=float,default=.4,
                        help='Admittance time constant. A changed value also reruns the nominal case.')
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--audit', action='store_true', help='Recheck both solvers and all raw traces')
    args=parser.parse_args()
    if args.audit:
        write_json(args.output/'summary.json', evaluate(args.root, args.case, args.output, seconds=args.seconds))
    else:
        benchmark(args.root,args.case,args.output,[args.method] if args.method else METHODS,args.workers,seconds=args.seconds)
