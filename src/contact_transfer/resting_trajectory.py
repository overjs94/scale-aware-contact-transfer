"""Fixed-mode transcription for declared dwells and released-arm retreat.

Only coordinates known to be stationary are eliminated. Every cell keeps
force witnesses, support reactions and all joint effort decisions. The same
Bellman or NLP backend is used as on the moving-object intervals.
"""
from dataclasses import replace
from time import perf_counter, process_time
from hashlib import sha256

import casadi as ca
import numpy as np

from .system import planning_effort
from .full_static import enabled
from .implicit_ddp import DDPLineSearchError
from .full_validation import bias_object,numeric_contact,support_patch_contains,validate_interval
from .optimization import equality,solve
from .trajectory import TrajectoryResult


def dwell_blocks(contacts, steps):
    """Partition only adjacent equal active sets. All cells have the same dt.

    With a stationary configuration and fixed dt, the per-cell force, effort,
    capability and friction constraints are identical within a block. There
    is no force slew term. One minimizer can be copied to every such cell.
    """
    active = [tuple((enabled(c, k), c.maintained_normal_min_N if k in c.maintained_steps else 0.)
                    for c in contacts) for k in range(steps)]
    starts = [0] + [k for k in range(1, steps) if active[k] != active[k-1]]
    return np.array(starts), np.diff(starts + [steps])


def resting_interval(p,left,right,cs,duration,n,settings,*,timings=None,custom=None,
                     configuration_update='independent_midpoint'):
    from .discretization import scheme, body_impulse, resting_update, root_arm_kernel
    configuration_update=resting_update(configuration_update)
    rule=scheme(configuration_update)
    from .full_trajectory import nominal_distribution
    # The reduced problem has no coupled midpoint kernel. Its own arm
    # functions are differentiated directly, with the same interval solver.
    cfg,backend=replace(settings,interval_derivatives='global').for_interval(custom)
    sys=p.system
    q=left.q
    if np.max(abs(q[sys.object_q]-right.q[sys.object_q]))>1e-8:
        raise ValueError('Resting formulation requires a stationary object')
    moving=[i for i,s in enumerate(sys.q_slices) if np.max(abs(q[s]-right.q[s]))>1e-8]
    if any(c.robot_index in moving and any(enabled(c,k) for k in range(n)) for c in cs):
        raise ValueError('Only released arms may retreat')
    if any(r.floating_base or r.nv!=r.n or r.nq!=r.n for r in p.robots):
        raise ValueError('Resting reduction requires fixed-base scalar joints')
    cols=np.array([j for i in moving for j in range(sys.q_slices[i].start,sys.q_slices[i].stop)],int)
    m=len(cols)
    roots = {i:root_arm_kernel(sys.robots[i],retreat=True,direct_sylvester=rule.direct_sylvester,centered=rule.centered) for i in moving} if rule.mass_root else {}
    # Torque minimization alone may take a long detour after release.
    # When configured, bound lateral TCP excursion about the release line.
    corridors={}
    cell=getattr(getattr(p,'task_definition',None),'workcell',None)
    if cell:
        for i in moving:
            radius=cell.slots[p.assignment[i]].get('retreat_radius_m')
            if radius is None:continue
            sl=sys.q_slices[i]
            start=p.robots[i].fk(q[sl],p.frames[i])[:3,3]
            end=p.robots[i].fk(right.q[sl],p.frames[i])[:3,3]
            axis=end-start
            projector=np.eye(3)-np.outer(axis,axis)/max(axis@axis,1e-16)
            corridors[i]=(start,projector,radius)
    original_steps = n
    starts, counts = np.arange(n), np.ones(n, dtype=int)
    if settings.interval_policy == 'compact' and not m:
        starts, counts = dwell_blocks(cs, n)
        n = len(starts)
    op=ca.Opti()
    # Elapsed time remains an explicit state even on a pure dwell.
    Q=op.variable(1+m,n+1)
    V=op.variable(m,n+1) if m else ca.MX.zeros(0,n+1)
    U=op.variable(sys.nu,n)
    dt=duration/original_steps
    H=op.variable(n) if moving else ca.DM.ones(n)*dt
    equality(op,Q[0,0])
    op.set_initial(Q[0,:], (dt*np.r_[starts,original_steps])[None,:])
    if m:
        op.subject_to(op.bounded(.9*dt,H,1.1*dt))
        op.set_initial(H,dt)
        equality(op,Q[1:,0]-q[cols])
        equality(op,Q[1:,-1]-right.q[cols])
        equality(op,V[:,0])
        equality(op,V[:,-1])
        s=np.linspace(0.,1.,n+1)
        dq=(right.q[cols]-q[cols])[:,None]
        op.set_initial(Q[1:,:],q[cols,None]+dq*s**2*(3.-2.*s))
        op.set_initial(V,dq*6.*s*(1.-s)/duration)
    effort_limit = ca.repmat(ca.DM(planning_effort(sys)),1,n)
    op.subject_to(op.bounded(-effort_limit,U,effort_limit))
    rows={}
    j=0
    for i in moving:
        rows[i]=np.arange(j,j+p.robots[i].n)
        j+=p.robots[i].n
    gravity=np.r_[*[r.gravity(q[s]) for r,s in zip(p.robots,sys.q_slices)],
                  bias_object(p,q[sys.object_q],np.zeros(sys.nv-sys.object_v.start))]
    maps={}
    for c in cs:
        gap,J,_,_=numeric_contact(p,c,q)
        if c.robot_index is None and (abs(gap)>1e-9 or not support_patch_contains(p,c,q)):
            raise ValueError('Resting support outside the verified contact patch')
        maps[c.name]=ca.DM(J.T)
    ends=[]
    impulses={c.name:[] for c in cs}
    seeds={}
    cost=0.
    for k in range(n):
        h=H[k]
        cell = int(starts[k])
        weight = int(counts[k])
        equality(op,Q[0,k+1]-Q[0,k]-weight*h)
        signature=tuple(c.name for c in cs if enabled(c,cell))
        if signature not in seeds:
            seeds[signature]=nominal_distribution(p,q,np.zeros(sys.nv),np.zeros(sys.nv),cs,cell,original_steps)
        u0,f0=seeds[signature]
        op.set_initial(U[:,k],u0)
        # Robot-on-object and object-on-robot impulses enter via the same
        # signed Jacobian. The static object balance retains every row.
        residual=h*(ca.DM(gravity)-sys.B@U[:,k])
        for c in cs:
            cap=c.capability
            if not enabled(c,cell):
                impulse=ca.DM.zeros(3 if cap.kind=='P' else 6)
            elif cap.kind=='P':
                normal=op.variable()
                ratio=op.variable(2)
                minimum = c.maintained_normal_min_N if cell in c.maintained_steps else 0.
                op.subject_to(op.bounded(h*minimum,normal,h*cap.normal_max))
                op.subject_to(ca.sumsqr(ratio)<=1.)
                impulse=ca.vertcat(cap.mu*normal*ratio,normal)
                f=f0[c.name]
                op.set_initial(normal,dt*f[2])
                op.set_initial(ratio,f[:2]/(cap.mu*f[2]) if f[2]>1e-10 else np.zeros(2))
                cost+=weight*h*c.tangent_ratio_regularization*ca.sumsqr(ratio)
            elif hasattr(cap,'reaction_with_witness'):
                impulse,w,r=cap.reaction_with_witness(op,scale=h,initial=dt*f0[c.name],
                    force_coordinates=c.force_coordinates or 'cartesian',return_auxiliary=True)
                cost+=weight*(1e-6*ca.sumsqr(w)/h+h*c.tangent_ratio_regularization*ca.sumsqr(r))
            else:
                impulse=cap.reaction(op,scale=h,initial=dt*f0[c.name])
            impulses[c.name].append(impulse)
            residual-=maps[c.name]@impulse
        for i,idx in rows.items():
            r=p.robots[i]
            sr=sys.robots[i]
            a,b=Q[1+idx,k],Q[1+idx,k+1]
            v,vn=V[idx,k],V[idx,k+1]
            if k<n-1:
                if i in corridors:
                    origin,P,radius=corridors[i]
                    delta=sr.fk(b,p.frames[i])[:3,3]-origin
                    op.subject_to(ca.sumsqr(ca.DM(P)@delta/radius)<=1.)
                op.subject_to(op.bounded(r.lower,b,r.upper))
                op.subject_to(op.bounded(-r.velocity,vn,r.velocity))
            sl=sys.v_slices[i]
            if rule.mass_root:
                momentum,speed=roots[i](a,b,v,vn,h)
                equality(op,b-a-h*speed)
                residual[sl]+=momentum-h*gravity[sl]
                cost+=h*.1*ca.sumsqr(v/ca.DM(r.velocity))
                continue
            equality(op,b-a-h*(v+vn)/2 if rule.average_velocity else b-a-h*vn)
            if rule.midpoint_dynamics:
                mid,speed=(a+b)/2,(v+vn)/2
                # A released scalar-joint arm has an exact midpoint update.
                # Evaluate its energy difference on that constraint even for
                # infeasible Newton iterates. Otherwise a trial position defect
                # divided by near-zero speed corrupts the impulse Jacobian.
                half=h*speed/2
                residual[sl]+=body_impulse(sr,mid-half,mid+half,v,vn,mid,speed,h,rule)-h*gravity[sl]
            else:
                residual[sl]+=sr.mass(a)@(vn-v)+h*(sr.bias(a,v)-gravity[sl])
            cost+=h*.1*ca.sumsqr(v/ca.DM(r.velocity))
        if m and k<n-1:
            full=ca.MX(ca.DM(q))
            full[cols]=Q[1:,k+1]
            for c in cs:
                if c.robot_index in moving:
                    op.subject_to(c.geometry(sys,full)[0]>=0)
        equality(op,residual)
        cost+=weight*h*(.1+.01*ca.sumsqr(U[:,k]/ca.DM(sys.effort)))
        ends.append(op.nx)
    op.minimize(cost)
    if timings is not None:
        initial=np.asarray(op.debug.value(op.x,op.initial()),dtype='<f8')
        timings.update(initial_sha256=sha256(initial.tobytes()).hexdigest(),nx=op.nx,ng=op.ng)
    wall,cpu=perf_counter(),process_time()
    retry = None
    if backend is None:
        sol,primal=solve(op,cfg)
    else:
        try:
            sol,primal=backend(op,Q,V,U,H,{},impulses,ends,cfg)
        except DDPLineSearchError as exc:
            # Multiplicities can change the merit-function scale. Restart the
            # same backend from its original seed with a single positive factor
            # on the entire objective. Retain the unscaled cost for readout.
            remaining = cfg.options.get('ipopt.max_cpu_time', 180.) - (process_time()-cpu)
            if n == original_steps or custom is not None or remaining <= 0:
                raise
            retry = dict(reason=str(exc), objective_scale=n/original_steps,
                         first_iterations=len(backend.history), remaining_cpu_s=remaining)
            if timings is not None:
                timings['dwell_retry'] = retry
            op.minimize(cost * retry['objective_scale'])
            cfg = replace(cfg, options={**cfg.options, 'ipopt.max_cpu_time':remaining})
            cfg, backend = cfg.for_interval()
            sol,primal=backend(op,Q,V,U,H,{},impulses,ends,cfg)
        except RuntimeError:
            if timings is not None and getattr(backend,'history',[]):
                timings.update(solver_cpu_s=process_time()-cpu,solver_wall_s=perf_counter()-wall,
                               last_iterate={k:float(x) for k,x in backend.history[-1].items()
                                             if isinstance(x,(int,float)) and np.isfinite(x)})
            raise
    if timings is not None:
        timings.update(solver_cpu_s=process_time()-cpu,solver_wall_s=perf_counter()-wall)
        if backend is None:
            stats = sol.stats()
            timings['termination'] = stats.get('return_status')
            if stats.get('iterations', {}).get('inf_du'):
                timings['dual'] = float(stats['iterations']['inf_du'][-1])
        elif getattr(backend, 'history', None):
            last = backend.history[-1]
            timings.update(termination=last.get('stop'), dual=last.get('dual'))
            if retry is not None:
                timings['unscaled_dual'] = last['dual']/retry['objective_scale']
        if n != original_steps:
            timings['dwell_block_sizes'] = counts.tolist()
    if getattr(backend,'batch_readout',False):
        sol.prepare([Q,V,U,H,cost,*(z for seq in impulses.values() for z in seq)])
    qfull=np.tile(q,(n+1,1))
    vfull=np.zeros((n+1,sys.nv))
    if m:
        qfull[:,cols]=np.asarray(sol.value(Q)).reshape(Q.shape)[1:].T
        vfull[:,cols]=np.asarray(sol.value(V)).reshape(V.shape).T
    ufull=np.asarray(sol.value(U)).reshape(U.shape).T
    dtfull=np.asarray(sol.value(H)).reshape(-1) if m else np.full(n,dt)
    P={key:np.stack([np.asarray(sol.value(z)).reshape(-1) for z in seq]) for key,seq in impulses.items()}
    if n != original_steps:
        # Reconstruct the actual discretization, including per-step impulses.
        qfull = np.tile(q, (original_steps+1,1))
        vfull = np.zeros((original_steps+1,sys.nv))
        dtfull = np.full(original_steps,dt)
        ufull = np.repeat(ufull, counts, axis=0)
        P = {key: np.repeat(values, counts, axis=0) for key,values in P.items()}
    result=TrajectoryResult(qfull,vfull,ufull,dtfull,P,float(sol.value(cost)),primal,0.,0.,0.,False,())
    result.configuration_update=configuration_update
    if rule.midpoint_contact:
        result.grasp_velocity_model='pmi_midpoint'
    result.objective_mode='fixed_mode_retreat' if moving else 'fixed_mode_dwell'
    result.continuation=dict(initial_seed='smooth',interval_derivatives=cfg.interval_derivatives,
        motion_iterations=[sol.stats().get('iter_count')],
        interval_backend=cfg.backend if backend is None else getattr(backend,'backend_name',type(backend).__name__),
        structure=dict(formulation='fixed_mode_to',unresolved_cells={}),
        stationary_object=True,free_arms=moving,object_coordinates_constrained_in_simulator=False)
    if n != original_steps:
        result.continuation['dwell_block_sizes'] = counts.tolist()
        if retry is not None:
            result.continuation['dwell_retry'] = retry
    check=validate_interval(p,result,cs)
    if not check['passed']:
        raise RuntimeError('Independent stationary check failed '+str(check))
    return result,cs,check
