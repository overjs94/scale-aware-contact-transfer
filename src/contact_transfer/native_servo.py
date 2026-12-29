"""Explicit, optional C++/Eigen backend for fixed-base predictive arm servos.

Build before the control loop. Dynamics are generated from the loaded URDF,
gravity, locks, tool frame and base transform. No precomputed robot matrices
are used in a timed call. Shared libraries live in private temporary directories.
"""
import ctypes as ct
from functools import lru_cache
import os
from pathlib import Path
import subprocess
import tempfile

import casadi as ca
import numpy as np


def _compile(cmd):
    try:
        subprocess.run(cmd,check=True,capture_output=True,text=True)
    except (OSError,subprocess.CalledProcessError) as exc:
        raise RuntimeError(f"Native servo build failed: {exc}\n{getattr(exc,'stderr','')[-1500:]}") from exc


@lru_cache(maxsize=1)
def _kernel():
    eigen = Path(os.environ.get('EIGEN3_INCLUDE_DIR',Path(ca.__file__).parent/'include/eigen3'))
    if not (eigen/'Eigen/Core').is_file():
        raise RuntimeError('Set EIGEN3_INCLUDE_DIR to the directory containing Eigen/Core')
    with tempfile.TemporaryDirectory() as td:
        lib = Path(td)/'servo.so'
        _compile([os.environ.get('CXX','c++'),'-std=c++17','-O3','-DNDEBUG','-shared','-fPIC',
                  '-I'+str(eigen),str(Path(__file__).with_name('pmi_servo.cpp')),'-o',str(lib)])
        library = ct.CDLL(str(lib))
        fn = library.ct_step
        fn.argtypes = [ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p,ct.c_int,
                       ct.c_void_p,ct.c_void_p,ct.c_void_p]
        fn.restype = ct.c_int
        return library


def _model(robot,frame):
    s = robot.symbolic()
    n = robot.nv
    data = ca.SX.sym('state',3*n)
    q,v,qd = data[:n],data[n:2*n],data[2*n:]
    outputs = (s.fk(q,frame),s.fk(qd,frame),s.jacobian(q,frame),s.jacobian(qd,frame),
               s.mass(q),s.bias(q,v),s.coriolis(q,v))
    y = ca.densify(ca.vertcat(*[ca.vec(t) for t in outputs]))
    if y.numel()!=32+13*n+2*n*n:
        raise ValueError('Unexpected model layout')
    fn = ca.Function('ct_mechanics',[data],[y],{'cse':True})
    return _compile_model(fn.serialize())


@lru_cache(maxsize=12)
def _compile_model(serialized):
    # Content (including frame, all transforms and inertias), never path or DOF.
    fn = ca.Function.deserialize(serialized)
    with tempfile.TemporaryDirectory() as td:
        gen = ca.CodeGenerator('dynamics.c')
        gen.add(fn)
        gen.generate(td+os.sep)
        src = Path(td)/'dynamics.c'
        with src.open('a') as f:
            f.write(f"""
int ct_model(const double *in, double *out) {{
    const double *args[{max(1,fn.sz_arg())}] = {{in}};
    double *res[{max(1,fn.sz_res())}] = {{out}};
    casadi_int iw[{max(1,fn.sz_iw())}];
    double w[{max(1,fn.sz_w())}];
    return ct_mechanics(args,res,iw,w,0);
}}
""")
        lib=Path(td)/'model.so'
        _compile([os.environ.get('CC','cc'),'-O2','-fPIC','-shared',str(src),'-lm','-o',str(lib)])
        model = ct.CDLL(str(lib)).ct_model
        model.argtypes = [ct.c_void_p,ct.c_void_p]
        model.restype = ct.c_int
        return model


class NativeServo:
    """One controller owns these mutable buffers. Run each instance serially."""
    def __init__(self,servo):
        self.fn = _kernel().ct_step
        self.model = _model(servo.robot,servo.frame)
        self.n = n = servo.robot.nv
        self.idx = np.array(servo.arm_indices,dtype=np.int32,copy=True)
        if not servo.midpoint or servo.robot.floating_base or not len(self.idx):
            raise ValueError('Eigen controller requires a fixed-base predictive arm')
        self.parameters = np.empty(42+3*n)
        self.input = np.empty(5*n+64)
        self.output = np.empty(4*n+40)
        self.args = (self.model,n,len(self.idx),self.idx.ctypes.data,int(servo.mass_root),
                     self.parameters.ctypes.data,self.input.ctypes.data,self.output.ctypes.data)

    def set_gains(self,s):
        np.concatenate((s.motion_k,s.motion_d,s.force_k,s.force_i,s.force_d,
                                               s.feedback_limit,s.integral_limit,s.joint_k,s.joint_d,
                                               s.robot.effort), out=self.parameters)

    def command(self,s,q,v,qd,vd,ad,ld,lm,rotation,dt):
        self.set_gains(s)
        np.concatenate((q,v,qd,vd,ad,ld,lm,np.asarray(rotation).reshape(9,order='F'),
                                         s.selection.force.ravel(order='F'),s.integral,[dt]), out=self.input)
        return self.commit(s,v,self.fn(*self.args))

    def commit(self,s,v,code):
        n,idx=self.n,self.idx
        if code==1:
            raise ValueError('Finite inputs, proper rotation and positive time step required')
        if code:
            raise RuntimeError(f'Native torque prediction failed (status {code})')
        y = self.output.copy()
        command,raw,posture,w = y[:4*n].reshape(4,n)
        integral,ef,error,motion,force,damping = y[4*n:-4].reshape(6,6)
        iterations,defect,sat,leak = y[-4:]
        if s.last:
            delta=.5*(v[idx]+s.last['start_velocity'])-s.last['midpoint_velocity']
            s._observations+=1
            s._squared_error+=float(delta@delta)
            s._max_error=max(s._max_error,float(np.max(abs(delta))))
        s.integral=integral
        s._steps+=1
        s._iterations+=int(iterations)
        s._max_iterations=max(s._max_iterations,int(iterations))
        s._max_defect=max(s._max_defect,float(defect))
        s.last=dict(force_error_contact=ef,motion_error_contact=error,
                    motion_feedback_contact=motion,force_feedback_contact=force,
                    force_damping_contact=damping,joint_impedance_torque=posture,
                    unclipped_torque=raw,saturated=bool(sat),iterations=int(iterations),
                    start_velocity=v[idx],midpoint_velocity=w[idx],impulse_residual=float(defect),
                    task_leakage=float(leak))
        return command
