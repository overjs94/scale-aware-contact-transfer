"""Paired evaluation of the two algebraically equivalent arm derivatives."""
import argparse
from pathlib import Path
from time import process_time_ns, perf_counter_ns

import casadi as ca
import numpy as np

from contact_transfer.discretization import root_arm_kernel
from contact_transfer.embodiments import load
from contact_transfer.full_recording import write_json


def derivative(arm, direct):
    n = arm.nv
    f = root_arm_kernel(arm, direct_sylvester=direct)
    x = ca.MX.sym('args',4*n+1)
    weights = ca.MX.sym('lambda',2*n)
    out = ca.vertcat(*f(*ca.vertsplit(x,[0,n,2*n,3*n,4*n,4*n+1])))
    H,grad = ca.hessian(ca.dot(out,weights),x)
    return ca.Function('weighted_stage',[x,weights],[out,grad,H])


def benchmark(rounds=8, samples=6):
    if rounds<2 or samples<1:
        raise ValueError('Need two orders and positive sample count')
    arm = load('franka_panda').symbolic()
    rng = np.random.default_rng(3)
    n = arm.nv
    inputs = []
    for _ in range(samples):
        q,v,vn = rng.normal(size=(3,n))
        h = rng.uniform(.02,.15)
        qn = q+h*(v+vn)/2
        inputs.append((np.r_[q,qn,v,vn,h],rng.normal(size=2*n)))
    names = ('material_ad','direct_sylvester')
    trials = {}
    functions = {}
    for name in names:
        started = process_time_ns()
        functions[name] = derivative(arm, name=='direct_sylvester')
        trials[name] = dict(build_cpu_s=(process_time_ns()-started)*1e-9,
                            cpu_ms_per_stage=[],wall_ms_per_stage=[])
    errors = np.zeros(3)
    for args in inputs:
        a,b = [functions[name](*args) for name in names]
        for i,(x,y) in enumerate(zip(a,b,strict=True)):
            x,y = np.array(x),np.array(y)
            if not (np.isfinite(x).all() and np.isfinite(y).all()):
                raise ValueError('Nonfinite derivative')
            np.testing.assert_allclose(x,y,atol=1.e-8,rtol=1.e-8)
            errors[i] = max(errors[i],np.max(abs(x-y)))
    for k in range(rounds):
        for name in (names if k%2==0 else names[::-1]):
            cpu,wall = process_time_ns(),perf_counter_ns()
            for args in inputs:
                functions[name](*args)
            trials[name]['cpu_ms_per_stage'].append((process_time_ns()-cpu)*1e-6/samples)
            trials[name]['wall_ms_per_stage'].append((perf_counter_ns()-wall)*1e-6/samples)
    for stats in trials.values():
        stats['median_cpu_ms'] = float(np.median(stats['cpu_ms_per_stage']))
        stats['median_wall_ms'] = float(np.median(stats['wall_ms_per_stage']))
    return dict(arm='franka_panda',n=n,seed=3,rounds=rounds,samples=samples,
                scope='one weighted arm stage including outputs, gradient and Hessian',
                maximum_absolute_error=dict(zip(('outputs','gradient','hessian'),errors.tolist())),
                trials=trials)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    write_json(args.output,benchmark())
