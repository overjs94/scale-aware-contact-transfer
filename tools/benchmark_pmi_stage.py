"""Paired joint PMI kernel timing and smooth-path position residuals.

CPU time for one arm only. Excludes contact assembly, IPOPT and MuJoCo.
"""
import argparse
from pathlib import Path
from time import process_time_ns

import casadi as ca
import numpy as np

from contact_transfer.discretization import root_arm_kernel
from contact_transfer.embodiments import load
from contact_transfer.full_recording import write_json


def benchmark(name, samples):
    arm = load(name)
    model = arm.symbolic()
    n = arm.nv
    q0,v0,a = np.random.default_rng(882).normal(0.,.4,(3,n))

    def state(h):
        return ca.DM(np.r_[q0-h*v0/2+h*h*a/8,q0+h*v0/2+h*h*a/8,
                           v0-h*a/2,v0+h*a/2,h])

    x = ca.MX.sym('x',4*n+1)
    args = ca.vertsplit(x,[0,n,2*n,3*n,4*n,4*n+1])
    calls, results = {}, {}
    steps = [.16,.08,.04,.02]
    for key,center in [('contact_pmi_scc',False),('contact_pmi_scc_centered',True)]:
        kernel = root_arm_kernel(model,direct_sylvester=not center,centered=center)
        y = ca.vertcat(*kernel(*args))
        f = ca.Function('values',[x],[y])
        df = ca.Function('derivative',[x],[ca.jacobian(y,x)])
        errors = []
        for h in steps:
            w = np.asarray(f(state(h))).ravel()[n:]
            errors.append(float(np.linalg.norm(h*(v0-w))))
        results[key] = dict(local_position_rad=errors,
                            local_order=(-np.diff(np.log2(errors))).tolist())
        for label,fn in [('value',f),('jacobian',df)]:
            if not np.isfinite(fn(state(steps[0]))).all():
                raise ValueError('Nonfinite kernel')
            calls[key,label] = fn

    # Run the same sequence in alternating order, including wrapper cost.
    times = {key:[] for key in calls}
    for k,h in enumerate(np.linspace(.02,.16,samples)):
        point = state(h)
        for key in (reversed(calls) if k%2 else calls):
            start = process_time_ns()
            out = calls[key](point)
            times[key].append((process_time_ns()-start)/1000.)
            if not np.isfinite(out).all():
                raise ValueError('Nonfinite kernel')
    for (key,label),values in times.items():
        results[key][label+'_cpu_us'] = dict(median=float(np.median(values)),
                                             p95=float(np.percentile(values,95)))
    return dict(steps_s=steps,arm_dof=n,schemes=results)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--arms',nargs='+',default=['franka_panda','rb5','ur5e'])
    ap.add_argument('--samples',type=int,default=100)
    args = ap.parse_args()
    if args.samples<2:
        ap.error('Use at least two samples to alternate order')
    write_json(args.output,dict(samples=args.samples,casadi=ca.__version__,
               scope='one arm, deterministic quadratic path, no contacts or NLP',
               results={name:benchmark(name,args.samples) for name in args.arms}))
