"""Pair torque-kernel CPU measurements using the exact same recorded inputs.

This *timing-only* benchmark resets integrators at the start of each window.
It never feeds the resulting commands to the physical replay or success gate.
"""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
from time import process_time_ns

import numpy as np
from scipy.spatial.transform import Rotation

from contact_transfer.full_execution import FullEpisode
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.hybrid_control import HybridSelection, HybridTorqueImpedance, contact_coordinates
from contact_transfer.paper_execution import CoupledContactController
from export_full_recording import load_recorded_plan
from report_sequences import digest, read_json


def inputs(episode, ctrl, path, starts, count):
    """Rebuild mixed measured wrenches from the controller's contact-frame log."""
    logs = read_json(path/'control.json')
    with np.load(path/'execution.npz',allow_pickle=False) as tr:
        t, q, ref = tr['time'],tr['q'],tr['q_reference']
        pose = tr['object_pose'][:,0]
    windows = []
    for start in starts:
        first = int(np.searchsorted(t,start))
        if not 0<first<=len(logs)-count:
            raise ValueError('Invalid kernel timing window')
        samples = []
        for k in range(first,first+count):
            i = episode.phase(t[k])[0]
            # Scalar joints, native implicitfast position update.
            v = (q[k]-q[k-1])/ctrl.dt
            target = ctrl.reference(t[k])
            np.testing.assert_allclose(target[0],ref[k],rtol=0.,atol=1e-10)
            if t[k]!=logs[k]['time']:
                raise ValueError('Unaligned feedback')
            p = pose[k,:3]
            R = Rotation.from_quat(pose[k,3:]).as_matrix()
            arms = []
            for j,r in enumerate(ctrl.robots):
                a,b = ctrl.offsets[j:j+2]
                cap = episode.problem.capabilities[j]
                T = r.fk(q[k,a:b],episode.problem.frames[j])
                Rc = R@episode.keyframes[i].rotations[j]
                reaction = episode.reactions(t[k])[j]
                force = Rc@reaction[3:]
                moment = Rc@reaction[:3]
                if cap.kind=='G':
                    moment += np.cross(p+R@episode.keyframes[i].positions[j]-T[:3,3],force)
                desired = np.r_[T[:3,:3].T@moment,force]
                H = contact_coordinates(T[:3,:3],Rc)
                measured = desired+H.T@logs[k]['force_error'][j]
                sel = (HybridSelection.normal() if cap.kind=='P' and episode.attached(j,t[k])
                       else HybridSelection(np.zeros(6)))
                args = (q[k,a:b],v[a:b],*(x[a:b] for x in target))
                kwargs = dict(reaction_desired=desired,reaction_measured=measured,
                              contact_rotation_world=Rc,dt=ctrl.dt)
                arms.append((sel,args,kwargs))
            samples.append(arms)
        windows.append(samples)
    return windows


def measure(servos, windows):
    total = 0
    for window in windows:
        for servo in servos:
            servo.reset()
        start = process_time_ns()
        for sample in window:
            for servo,(selection,args,kwargs) in zip(servos,sample):
                servo.selection = selection
                servo.command(*args,**kwargs)
        total += process_time_ns()-start
    return total/1e6/sum(map(len,windows))


def benchmark(root, folder, starts=(4.,14.,22.), count=80, rounds=4):
    if rounds<=0 or rounds%2 or count<=0 or not starts:
        raise ValueError('Need positive windows and a balanced number of rounds')
    plan = read_json(folder/'planning.json')
    path = folder/'replay'/'native'
    result = read_json(folder/'replay'/'result.json')
    if plan['task']!='panel' or not result['scope']['full_reoptimization']:
        raise ValueError('Requires a complete panel run')
    with TemporaryDirectory() as td:
        p, keys, *_ = load_recorded_plan(root,'panel',model_directory=Path(td)/'models')
        intervals = [load_interval(folder/f"interval{x['index']}.npz",x['endpoints_sha256'])
                     for x in plan['intervals']]
        cs = [interval_contacts(p,k,keys[k],len(r.dt)) for k,r in enumerate(intervals)]
        ep = FullEpisode(p,keys,intervals,cs,torque_integration='sampled')
        if (ep.identity()[1]!=result['native']['plan_id'] or ep.control_mode!='hybrid_feedback'
                or p.task_definition.configuration.execution.online_allocation):
            raise ValueError('Unexpected reference or control mode')
        before = CoupledContactController(ep)
        ep.torque_integration = 'pmi'
        after = CoupledContactController(ep)
        ctrls = {'sampled':before.servos,'pmi':after.servos}
        if not all(isinstance(s,HybridTorqueImpedance) and s.midpoint==(mode=='pmi')
                   for mode,servos in ctrls.items() for s in servos):
            raise ValueError('Expected matched torque arms')
        windows = inputs(ep,before,path,starts,count)
        timings = {key:[] for key in ctrls}
        for servos in ctrls.values():
            measure(servos,[windows[0][:10]])
        for n in range(rounds):
            for mode in (list(ctrls) if n%2==0 else reversed(ctrls)):
                timings[mode].append(measure(ctrls[mode],windows))
    return dict(execution_sha256=digest(path/'execution.npz'),control_sha256=digest(path/'control.json'),
                starts_s=starts,steps_per_window=count,arms=len(before.servos),rounds=rounds,
                cost='sum over torque arms per tick, CPU ms, no sensing or simulation',
                measured_cpu_ms=timings,median_cpu_ms={k:float(np.median(t)) for k,t in timings.items()})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--baseline',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    write_json(args.output,benchmark(args.root,args.baseline))
