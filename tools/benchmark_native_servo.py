"""Compare end-to-end torque calls and separately time a paced C++ loop."""
import argparse
import ctypes as ct
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np

from benchmark_pmi_servo import inputs
from contact_transfer.full_execution import FullEpisode
from contact_transfer.full_recording import load_interval, write_json
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.native_servo import _kernel
from contact_transfer.paper_execution import CoupledContactController
from export_full_recording import load_recorded_plan
from report_sequences import digest, read_json


class Arm(ct.Structure):
    _fields_ = [('model',ct.c_void_p),('n',ct.c_int),('a',ct.c_int),('idx',ct.c_void_p),
                ('root',ct.c_int),('gains',ct.c_void_p),('input',ct.c_void_p),('output',ct.c_void_p)]


def statistics(times):
    return dict(samples=len(times),mean_us=float(np.mean(times)),median_us=float(np.median(times)),
                p99_us=float(np.percentile(times,99)),p999_us=float(np.percentile(times,99.9)),
                max_us=float(max(times)),over_1ms=int(np.sum(np.asarray(times)>1000.)))


def paired(ctrl, windows, rounds):
    for s in ctrl:
        s.reset()
    outputs,packed,wall,cpu=[],[],[],[]
    for cycle in range(rounds+1):  # first cycle for parity and warm-up
        for window in windows:
            for s in ctrl:
                s.reset()
            started=time.process_time_ns()
            for sample in window:
                t=time.perf_counter_ns()
                cmd=[]
                for servo,(sel,args,kwargs) in zip(ctrl,sample,strict=True):
                    servo.selection=sel
                    cmd.append(servo.command(*args,**kwargs))
                elapsed=(time.perf_counter_ns()-t)/1000.
                if cycle:
                    wall.append(elapsed)
                else:
                    outputs.append(np.concatenate(cmd))
                    if ctrl[0].native is not None:
                        packed.append([s.native.input.copy() for s in ctrl])
            if cycle:
                cpu.append((time.process_time_ns()-started)/1000./len(window))
    return dict(wall=statistics(wall),mean_cpu_us=float(np.mean(cpu))),np.array(outputs),packed


def native_loop(ctrl,packed,expected,block,repeats):
    bench=_kernel().ct_benchmark
    bench.argtypes=[ct.POINTER(Arm),ct.c_int,ct.c_int,ct.c_int,ct.c_int,ct.c_int,ct.c_void_p,ct.c_void_p]
    bench.restype=ct.c_int
    arms=(Arm*len(ctrl))()
    buffers=[]
    for j,servo in enumerate(ctrl):
        b=servo.native
        data=np.ascontiguousarray([row[j] for row in packed])
        ans=np.empty((len(data),len(b.output)))
        buffers.append((data,ans))
        arms[j]=Arm(ct.cast(b.model,ct.c_void_p),b.n,len(b.idx),b.idx.ctypes.data,int(servo.mass_root),
                    b.parameters.ctypes.data,data.ctypes.data,ans.ctypes.data)
    stats={}
    for period in (0,1000):
        duration=np.empty(repeats*len(packed))
        latency=np.empty_like(duration)
        rc=bench(arms,len(ctrl),len(duration),len(packed),block,period,
                 duration.ctypes.data,latency.ctypes.data)
        if rc:
            raise RuntimeError(f'Native timing failed: {rc}')
        result=np.concatenate([buf[1][:,:s.native.n] for s,buf in zip(ctrl,buffers)],axis=1)
        np.testing.assert_allclose(result,expected,atol=1.e-10,rtol=0.)
        if period:
            stats.update(paced_compute=statistics(duration),release_to_finish=statistics(latency))
        else:
            stats['continuous_compute']=statistics(duration)
    return stats


def audit(root,folder,rounds,repeats):
    if rounds<1 or repeats<1:
        raise ValueError('Positive repetition counts required')
    plan=read_json(folder/'planning.json')
    run=folder/'replay'
    rep=read_json(run/'result.json')
    path=run/'native'
    if not plan['planned'] or plan['task']!='panel' or not rep['scope']['full_reoptimization']:
        raise ValueError('Complete panel run required')
    starts=(4.,14.,22.)
    block=80
    variants=('pmi','pmi_eigen','pmi_root','pmi_root_eigen')
    with TemporaryDirectory() as td:
        p,keys,*_=load_recorded_plan(root,'panel',model_directory=Path(td)/'models')
        intervals=[load_interval(folder/f"interval{x['index']}.npz",x['endpoints_sha256'])
                   for x in plan['intervals']]
        contacts=[interval_contacts(p,k,keys[k],len(r.dt)) for k,r in enumerate(intervals)]
        ep=FullEpisode(p,keys,intervals,contacts,torque_integration='pmi')
        if (ep.identity()[1]!=rep['native']['plan_id'] or ep.control_mode!='hybrid_feedback'
                or p.task_definition.configuration.execution.online_allocation):
            raise ValueError('Unmatched episode')
        controls={}
        start=time.perf_counter()
        for mode in variants:
            ep.torque_integration=mode
            controls[mode]=CoupledContactController(ep)
        init=time.perf_counter()-start
        windows=inputs(ep,controls['pmi'],path,starts,block)
        out=dict(execution_sha256=digest(path/'execution.npz'),control_sha256=digest(path/'control.json'),
                 starts_s=starts,steps_per_window=block,rounds=rounds,repeats=repeats,
                 setup_including_compilation_wall_s=init,
                 scope='three torque calls per tick, no I/O, physics, observer or reference synthesis',
                 trials={})
        results={}
        for mode,ctl in controls.items():
            stats,commands,packed=paired(ctl.servos,windows,rounds)
            results[mode]=commands
            if mode.endswith('_eigen'):
                reference=results[mode.removesuffix('_eigen')]
                np.testing.assert_allclose(commands,reference,atol=1.e-7,rtol=0.)
                stats['max_torque_difference_Nm']=float(np.max(abs(reference-commands)))
                stats.update(native_loop(ctl.servos,packed,commands,block,repeats))
            out['trials'][mode]=stats
            print(mode,stats,flush=True)
    return out


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--baseline',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--rounds',type=int,default=4)
    parser.add_argument('--repeats',type=int,default=50)
    args=parser.parse_args()
    write_json(args.output,audit(args.root,args.baseline,args.rounds,args.repeats))
