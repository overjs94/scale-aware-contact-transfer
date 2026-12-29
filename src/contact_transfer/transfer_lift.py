"""Three-arm load transfer with a wheeled RBY1 and an independent support.

During the docked lift only, torso and base are nominally at rest. The two
arm subtrees then decouple exactly in the planner. The native model has one
free chassis, a common torso, wheels and fingers. No body weld is used.
"""
from dataclasses import replace
from time import perf_counter, process_time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .contacts import Capability,contact_basis
from .contracted import pose_matrix
from .full_pipeline import scenario_solver_settings
from .full_recording import write_json,save_interval
from .full_validation import validate_interval,numeric_contact
from .mobile_panel import MobileCase,MobileController,targets,object_reference,planning_contact_bounds
from .robot import Robot
from .source_transfer import refine_source_and_transfer
from .generalized_load import GeneralizedTaskLoad
from .system import MechanicalSystem, planning_effort
from .strict_pmi import strict_settings, strict_status, small_barrier
from .trajectory import Contact,TrajectoryResult,interval_structure,solve_cito


GROUPS=('edge_grip','under_right','under_left')
FRAMES=('grasp_reference','tip_left','tip')


class LiftAdmittance(MobileController):
    """Measured point-force feedback on the two spherical support tools."""
    DEFAULT_TIME_CONSTANT_S = .4
    mobility = .003

    def __init__(self,plan,scene,*,time_constant_s=DEFAULT_TIME_CONSTANT_S):
        if not np.isfinite(time_constant_s) or time_constant_s <= 0:
            raise ValueError('Expected a positive finite admittance time constant')
        self.time_constant_s = float(time_constant_s)
        super().__init__(plan,scene)
        self.offset=np.zeros((2,3))
        self.left=[j for j,n in enumerate(self.case.rby.joint_names) if n.startswith('left_arm_')]
        self.tools=[scene.model.geom(name).id for name in
                    ('rby_contact_left_collision_0','panda_tool_collision_0')]
        self.panel=scene.model.geom('panel_collision_0').id
        self.release=self.case.data['fixed_release']
        # Interpolate reaction averages at cell centres. Do not command
        # support past the release boundary.
        centres=(plan.times[1:]+plan.times[:-1])/2
        centres[np.searchsorted(centres,self.release)]=self.release
        self.centres=centres

    def reaction_reference(self,t):
        i=int(np.searchsorted(self.centres,t))
        if i==0 or i==len(self.centres):
            return self.plan.reactions[0 if i==0 else -1]
        a=(t-self.centres[i-1])/(self.centres[i]-self.centres[i-1])
        a=a*a*(3-2*a)
        return (1-a)*self.plan.reactions[i-1]+a*self.plan.reactions[i]

    def observe(self,mj,model,data,t):
        # Reaction on the tool, world axes. The reference uses J_tool - J_panel.
        measured=np.zeros_like(self.offset)
        for k in range(data.ncon):
            c=data.contact[k]
            if self.panel not in (c.geom1,c.geom2):
                continue
            tool=c.geom1 if c.geom2==self.panel else c.geom2
            if tool not in self.tools:
                continue
            local=np.zeros(6)
            mj.mj_contactForce(model,data,k,local)
            measured[self.tools.index(tool)]+=(1 if tool==c.geom2 else -1)*(
                c.frame.reshape(3,3).T@local[:3])
        desired=self.reaction_reference(t)[1:,3:]
        error=measured-desired
        if t<.6:
            error[:]=0.
        if t>=self.release:
            error[1]=0.
        dt=model.opt.timestep
        if getattr(self,'normal_only',False):
            error=np.outer(error@self.normal,self.normal)
        self.offset=(self.offset+dt*self.mobility*error)/(1.+dt/self.time_constant_s)
        self.offset*=np.minimum(1.,.006/np.maximum(np.linalg.norm(self.offset,axis=1),1e-12))[:,None]

    def command(self,q,v,desired,velocity,acceleration):
        adjusted=desired.copy()
        R=self.scene.data.xmat[self.base_body].reshape(3,3)
        left=R@self.case.rby.jacobian(q[:self.n],'tip_left')[3:,self.left]
        fixed=self.case.panda.jacobian(q[self.n:],'tip')[3:]
        for idx,J,dx in zip((self.left,slice(self.n,None)),(left,fixed),self.offset):
            adjusted[idx]+=J.T@np.linalg.solve(J@J.T+.02**2*np.eye(3),dx)
        return super().command(q,v,adjusted,velocity,acceleration)


class GuardedLiftAdmittance(LiftAdmittance):
    """Hold the last loaded reaction until departure and budget PD effort.

    Only the support admittance uses the normal preload. Feedforward uses
    the plan on every arm. The docked lift has fixed nominal panel attitude.
    """
    def __init__(self, plan, scene, *, guard, **options):
        from .servo_reserve import ServoReserve
        super().__init__(plan, scene, **options)
        self.servo = ServoReserve(scene, **guard['servo'])
        self.mobility = guard.get('force_mobility_m_per_Ns', self.mobility)
        if type(self.mobility) not in (int,float) or not np.isfinite(self.mobility) or self.mobility<=0:
            raise ValueError('Expected positive finite force mobility')
        self.floor = guard['normal_reference_min_N']
        if not 0 < self.floor <= self.case.data['optimization']['point_normal_max']:
            raise ValueError('Invalid normal preload reference')
        source = plan.source
        j = source['source_group_ids'].index(GROUPS[2])
        normal = source['target_normals'][j]
        axes = [Rotation.from_quat(frame['object_pose'][3:]).apply(normal)
                for frame in self.case.data['keyframes'] if frame['time'] <= self.release]
        if not np.allclose(axes, axes[0], atol=1.e-10) or not np.isclose(np.linalg.norm(axes[0]),1.):
            raise ValueError('Expected a fixed unit support normal during the lift')
        self.normal = axes[0]
        self.normal_only = guard.get('normal_only', False)
        if type(self.normal_only) is not bool:
            raise ValueError('Expected a Boolean normal feedback selector')
        if self.normal_only:
            other = source['target_normals'][source['source_group_ids'].index(GROUPS[1])]
            if not np.allclose(other, normal, rtol=0., atol=1.e-10) or getattr(plan,'drive',None) is not None:
                raise ValueError('Normal-only guard requires parallel stationary support normals')
        self.last_loaded = np.searchsorted(self.centres, self.release)-1

    def reaction_reference(self, t):
        if self.centres[self.last_loaded] <= t < self.release:
            return self.plan.reactions[self.last_loaded]
        return super().reaction_reference(t)

    def observe(self, mj, model, data, t):
        super().observe(mj, model, data, t)
        if .6 <= t < self.release:
            # Modify the outer loop only. Preserve the common displacement cap.
            nominal = self.reaction_reference(t)[2,3:]
            target = self.normal * max(self.floor, self.normal @ nominal)
            dt = model.opt.timestep
            correction=nominal-target
            if getattr(self,'normal_only',False):
                correction=self.normal*(self.normal@correction)
            self.offset[1] += (self.mobility*dt/(1.+dt/self.time_constant_s)) * correction
            self.offset[1] *= min(1.,.006/max(np.linalg.norm(self.offset[1]),1.e-12))

    def command(self, q, v, desired, velocity, acceleration):
        reference = super().command(q, v, desired, velocity, acceleration)
        return self.servo.apply(q, v, reference)


class CarryAdmittance(LiftAdmittance):
    """Force feedback for nodal mobile plans with two separate release events."""
    def __init__(self,plan,scene,*,time_constant_s=LiftAdmittance.DEFAULT_TIME_CONSTANT_S):
        super().__init__(plan,scene,time_constant_s=time_constant_s)
        # Unlike handover impulses, these are instantaneous forces at the knots.
        self.centres = plan.times
        self.mobile_release = self.case.data['release_time']
        if len(plan.reactions) != len(plan.times):
            raise ValueError('Carry admittance requires nodal reactions')

    def reaction_reference(self,t):
        loads = super().reaction_reference(t).copy()
        rolling=getattr(self.plan,'rolling',None)
        if rolling is not None and self.plan.drive.active(t):
            loads[:2]=rolling.sample(t)[0]
        if t >= self.release:
            loads[2] = 0.
        if t >= self.mobile_release:
            loads[:2] = 0.
        return loads

    def observe(self,mj,model,data,t):
        super().observe(mj,model,data,t)
        if t >= self.release:
            self.offset[1] = 0.
        if t >= self.mobile_release:
            self.offset[0] = 0.


class GuardedCarryAdmittance(GuardedLiftAdmittance, CarryAdmittance):
    """Apply the PD governor and preload to a nodal carry with two releases.

    CarryAdmittance installs the nodal clock before GuardedLiftAdmittance
    locates the last loaded sample. Its two releases still clear feedback.
    """


def measured_envelopes(data,source,trace,*,histories=None):
    """Check net reactions on the tools at the contracted panel anchors.

    Use mobile_report's loaded windows and numerical acceptance bands.
    The wrench stored by MuJoCo acts on the second geometry.
    """
    cfg=data['optimization']
    poses=trace.object_pose[:,0]
    basis=Rotation.from_quat(poses[:,3:]).as_matrix()
    pairs=trace.contact_pair
    panel=pairs=='panel_collision_0'
    checks={}
    for i,prefix in enumerate(('rby_pad_','rby_contact_left_collision_','panda_tool_collision_')):
        gid=GROUPS[i]
        anchor=source['source_group_ids'].index(gid)
        position=source['target_positions_m'][anchor]
        axes=basis@contact_basis(source['target_normals'][anchor])
        origin=poses[:,:3]+basis@position
        mask=panel.any(axis=1)&np.char.startswith(pairs,prefix).any(axis=1)
        t=np.rint(trace.contact_time[mask]/trace.metadata['timestep']).astype(int)
        w=trace.contact_wrench[mask]*np.where(panel[mask,0],1.,-1.)[:,None]
        w[:,:3]+=np.cross(trace.contact_position[mask]-origin[t],w[:,3:])
        net=np.zeros((len(poses),6))
        np.add.at(net,t,w)
        active=(trace.time>=2.)&(trace.time<(data['fixed_release'] if i==2 else data['seat_time']))
        local=np.transpose(axes[active],(0,2,1))
        force=np.einsum('nij,nj->ni',local,net[active,3:])
        moment=np.einsum('nij,nj->ni',local,net[active,:3])
        if histories is not None:
            histories[gid] = (trace.time[active], moment, force)
        if i==0:
            f=float(np.max(abs(force)-cfg['gripper_force_bounds']))
            m=float(np.max(abs(moment)-cfg['gripper_moment_bounds']))
        else:
            n=force[:,2]
            f=float(max(np.max(-n),np.max(n-cfg['point_normal_max']),
                        np.max(np.linalg.norm(force[:,:2],axis=1)-cfg['point_mu']*n)))
            m=0.
        worst=np.max(abs(moment),axis=1) if i==0 else np.linalg.norm(force[:,:2],axis=1)-cfg['point_mu']*n
        checks[gid]=dict(peak_force_violation_N=max(0.,f),peak_moment_violation_Nm=max(0.,m),
                         peak_moment_or_friction_time_s=float(trace.time[active][np.argmax(worst)]),
                         peak_normal_N=float(np.max(force[:,2])),passed=f<.1 and m<.01)
    return checks


class BoxWrench(Capability):
    def check(self,wrench):
        if self.kind!='G' or not np.array_equal(self.H,np.eye(6)):
            raise ValueError('Only the mobile six-axis box is supported')
        err=max(0.,float(np.max(abs(wrench)-self.bounds)))
        return dict(feasible=err<=1e-7,primal_residual=err)


def setup(directory, support, config):
    if len(config['steps'])!=3 or any(type(k)!=int or k<2 for k in config['steps']):
        raise ValueError('Three positive lift grids of at least two cells required')
    if not all(np.isfinite(config[k]) and config[k]>0 for k in
               ('velocity_weight','chart_reconstruction_limit_rad','retreat_m')):
        raise ValueError('Positive finite lift settings required')
    if type(config.get('cito_small_barrier',False)) is not bool:
        raise ValueError('cito_small_barrier must be boolean')
    if type(config.get('precheck_dwell',False)) is not bool:
        raise ValueError('precheck_dwell must be boolean')
    shared=config.get('shared_tool',False)
    if not isinstance(shared,bool):
        raise ValueError('shared_tool must be boolean')
    case=MobileCase.load(shared_tool_directory=directory if shared else None)
    d=case.data
    source=refine_source_and_transfer(case.path.parent/d['source_file'],enabled=d['source_refinement'],
                                      robustness_enabled=config.get('source_robustness', True))
    indices=[source['source_group_ids'].index(k) for k in GROUPS]
    points=np.array(source['target_positions_m'])[indices]
    normals=np.array(source['target_normals'])[indices]
    # The gripper TCP is angled relative to the material normal. Place a
    # massless planning frame at the same point with contact-aligned axes.
    tree=ET.parse(case.rby.path)
    Rtool=Rotation.from_quat(d['tool_rotations'][0]).as_matrix()
    offset=Rtool.T@contact_basis(normals[0])@np.diag([1.,-1.,-1.])
    ET.SubElement(tree.getroot(),'link',name=FRAMES[0])
    j=ET.SubElement(tree.getroot(),'joint',name='grasp_mount',type='fixed')
    ET.SubElement(j,'parent',link='tip_right')
    ET.SubElement(j,'child',link=FRAMES[0])
    ET.SubElement(j,'origin',rpy=' '.join(map(str,Rotation.from_matrix(offset).as_euler('xyz'))))
    path=directory/'planning-rby.urdf'
    tree.write(path)
    arms=[]
    for side in ('right','left'):
        locked={name:float(x) for name,x in zip(case.rby.joint_names,case.ready)
                if not name.startswith(side+'_arm_')}
        arms.append(Robot(path,locked_joints=locked))
    if support=='rb5':
        cfg=config[support]
        if cfg['control']!='position' or not all(np.isfinite(cfg[g]) and cfg[g]>0 for g in ('kp','kd')):
            raise ValueError('Expected a position-controlled support with positive gains')
        T=np.eye(4)
        T[:3,3]=cfg['base_position']
        case.panda=Robot(case.path.parent.parent/'panel_fixture'/'rb5_point.urdf',base_pose=T)
        d['fixed_support']=cfg
        d['panda_seed']=cfg['seed']
        d['tool_rotations'][2]=Rotation.from_euler('z',cfg['tool_yaw']).as_quat().tolist()
    elif support!='panda':
        raise ValueError('Unknown support arm')
    if shared and support=='rb5':
        from .spherical_tool import mount
        case.panda, d['external_support_tool']=mount(
            case.panda,directory/'external-support.urdf',ee_frame='tcp')
    arms.append(case.panda)
    robot_indices=[[case.rby.joint_names.index(n) for n in r.joint_names] for r in arms[:2]]
    sys=MechanicalSystem([r.symbolic() for r in arms],case.panel.symbolic())
    sys.effort_reserve_fraction=config.get('tracking_reserve',{}).get('effort_fraction',0.)
    planning_effort(sys)  # Validate before constructing a solver.
    task=SimpleNamespace(id='shared_lift',object=case.panel)
    def task_load(q):
        # World-aligned disturbances about the panel origin, moment first.
        J = case.panel.jacobian(q, 'panel', 'world_aligned')
        return GeneralizedTaskLoad(-case.panel.gravity(q), J.T,
                                   np.diag(d['optimization']['disturbance_scale']))

    return SimpleNamespace(case=case,source=source,points=points,normals=normals,task_load=task_load,
        system=sys,robots=arms,task_definition=task,indices=robot_indices,config=config)


def lift_contacts(p,k,n):
    cfg=p.case.data['optimization']
    # Tighten the planning set only. measured_envelopes uses the original
    # physical limits, independently of the requested tracking reserves.
    reserve=p.config.get('tracking_reserve', {})
    minimum,grip=planning_contact_bounds(cfg,reserve)
    caps=[BoxWrench('G',H=np.eye(6),bounds=grip.tolist())]
    caps+=[Capability('P',mu=cfg['point_mu'],normal_max=cfg['point_normal_max'])]*2
    contacts=[]
    for i,cap in enumerate(caps):
        # The departing support can continue exerting a force if contact
        # persists. Only unilateral contact physics determines when it stops.
        held=tuple(range(n)) if i!=2 or k<2 else ()
        contacts.append(Contact(GROUPS[i],p.points[i],p.normals[i],cap,robot_index=i,
              frame=FRAMES[i],object_frame='panel',attached_steps=held if i==0 else (),
              maintained_steps=held if i else (),sticking_steps=held if i else (),
              maintained_normal_min_N=minimum if i else 0.,
              project_to_surface=i>0,align_normal=i>0,
              force_coordinates="scaled_tangent" if i else None,
              tangent_ratio_regularization=1e-6 if i else 0.,
              tangent_bounds=(np.full(2,-.03),np.full(2,.03)) if i else None))
    return contacts


def lift_keys(p, *, target_record=None):
    """Keep the original sequential IK seed available for controlled comparisons."""
    if hasattr(p,'target_record'):
        if target_record is not None and target_record!=p.target_record:
            raise ValueError('Changed realized keyframes')
        return [np.array(q) for q in p.target_record['keys']]
    seeds=lift_ik(p)
    if 'joint_target' not in p.config:
        if target_record is not None:
            raise ValueError('Unexpected target realization')
        return seeds
    from .lift_realization import install_target,solve_target
    if target_record is None:
        target_record=solve_target(p,seeds,lift_contacts(p,0,p.config['steps'][0]),p.config['joint_target'])
    return install_target(p,target_record,seeds)


def lift_ik(p):
    case=p.case
    seed=case.ready.copy()
    seed[case.arm_indices]=case.data['rby_seed']
    seeds=[seed[j] for j in p.indices]+[np.array(case.data['panda_seed'])]
    keys=[]
    for i,key in enumerate(case.data['keyframes'][:4]):
        qo=object_reference(case,key['time'])[0]
        To=pose_matrix(qo)
        poses=targets(case,key['time'],p.source)
        poses[0][:3,:3]=To[:3,:3]@contact_basis(p.normals[0])@np.diag([1.,-1.,-1.])
        if i==3:
            poses[2][:3,3]=To[:3,3]+To[:3,:3]@p.points[2]-[0,0,p.config['retreat_m']]
        for j,(r,frame,T) in enumerate(zip(p.robots,FRAMES,poses)):
            def error(q):
                pose=r.fk(q,frame)
                rotation=Rotation.from_matrix(T[:3,:3].T@pose[:3,:3]).as_rotvec()
                return np.r_[pose[:3,3]-T[:3,3],rotation if j==0 else rotation[:2]]
            if max(abs(error(seeds[j])))<1e-12:
                continue
            q=least_squares(lambda x: np.r_[error(x),1e-5*(x-seeds[j])],
                            seeds[j],bounds=(r.lower,r.upper),max_nfev=200,
                            ftol=1e-13,xtol=1e-13,gtol=1e-13).x
            for _ in range(12):
                if max(abs(error(q)))<1e-12:
                    break
                J=r.jacobian(q,frame)
                step=np.linalg.lstsq(np.vstack((J[3:],J[:3 if j==0 else 2])),-error(q),rcond=1e-9)[0]
                q=np.clip(q+step,r.lower,r.upper)
            if max(abs(error(q)))>1e-10:
                raise RuntimeError(f'IK closure {j} at {i}: {error(q)}')
            seeds[j]=q
        keys.append(np.concatenate([*seeds,qo]))
    return keys


def initial(p,k,left,right,steps,h,contacts):
    sys=p.system
    t=np.linspace(0.,1.,steps+1)
    Q=left+np.outer(t**2*(3-2*t),right-left)
    V=np.zeros((steps+1,sys.nv))
    V[1:-1,:sys.object_v.start]=np.gradient(Q[:,:sys.object_q.start],h,axis=0)[1:-1]
    V[1:-1,sys.object_v.start+5]=np.gradient(Q[:,sys.object_q.start+2],h)[1:-1]
    U=[]
    impulses={c.name:[] for c in contacts}
    for q in Q[:-1]:
        qo=q[sys.object_q]
        gravity=p.case.panel.gravity(qo)
        maps=[numeric_contact(p,c,q)[1] for c in contacts]
        # Least squares equilibrium in the panel axes, vertical loads only.
        cols=np.stack([J[2,sys.object_v] for J in maps[1:]],axis=1)
        grip=maps[0][:,sys.object_v].T
        inv=np.linalg.inv(grip)
        f=np.zeros(2)
        active=1 if k==2 else 2
        f[:active]=np.linalg.lstsq((inv@cols)[:3,:active],(inv@gravity)[:3],rcond=None)[0]
        f=np.maximum(f,0)
        w=[inv@(gravity-cols@f),np.r_[0.,0.,f[0]],np.r_[0.,0.,f[1]]]
        tau=np.concatenate([r.gravity(q[s]) for r,s in zip(p.robots,sys.q_slices)])
        for c,J,force in zip(contacts,maps,w):
            impulses[c.name].append(h*force)
            tau-=J[:,:sys.nu].T@force
        U.append(tau)
    return TrajectoryResult(Q,V,np.array(U),np.full(steps,h),
             {key:np.array(a) for key,a in impulses.items()},0.,0.,0.,0.,0.,False,())


def lift_dwell(left, right, contacts, steps):
    # Only a constant lift reference with all sites maintained can be reduced.
    cells = set(range(steps))
    return (bool(contacts) and np.max(np.abs(left-right)) < 1e-10
            and not interval_structure(contacts, steps)['unresolved_cells']
            and all(not c.release_at_end and not c.released_steps
                    and (c.nodes is None or set(c.nodes) == cells)
                    and (set(c.attached_steps) == cells if c.capability.kind == 'G' else
                         set(c.sticking_steps) == set(c.maintained_steps) == cells)
                    for c in contacts))


def dwell_feasibility(p, q, contacts):
    """Check the nominal static balance before spending a nonlinear solve.

    Only valid for lift_dwell with fixed anchors and continuous maintenance.
    A feasible witness does not certify the subsequent motion.
    """
    from .generalized_conic import SupportedPoint, fixed_generalized_margin
    sys = p.system
    load = p.task_load(q[sys.object_q])
    # At fixed rho=0 both vertices impose nominal balance. Avoid 64 copies.
    task = GeneralizedTaskLoad(load.nominal, load.E[:, -1:], np.eye(1))
    maps, tmaps, caps = [], [], []
    for c in contacts:
        J = numeric_contact(p,c,q)[1]
        point = c.capability.kind == 'P'
        X = np.c_[np.zeros((sys.nv,3)),J.T] if point else J.T
        maps.append(-X[sys.object_v])
        tmaps.append(np.asarray(sys.B).T@X)
        caps.append(SupportedPoint(c) if point else c.capability)
    gravity = np.concatenate([r.gravity(q[s]) for r,s in zip(p.robots,sys.q_slices)])
    result = fixed_generalized_margin(maps,task,caps,torque_gravity=gravity,torque_maps=tmaps,
                                      effort=planning_effort(sys),fixed_rho=0.)
    return dict(backend=result['backend'],status=result['status'],feasible=result['certificate'],
                residual=result['primal_residual'] if result['certificate'] else None)


def check_lift_pmi(report, row, result, dwell):
    from .discretization import resting_update
    update = 'contact_pmi_scc_centered'
    strict_status(report, row)
    meta = result.continuation
    steps = meta['motion_iterations']
    if (not report.get('strict') or report.get('configuration_update') != update
            or report.get('derivatives') != 'implicit-sx' or report.get('max_iterations') != 240
            or result.configuration_update != (resting_update(update) if dwell else update)
            or result.objective_mode != ('fixed_mode_dwell' if dwell else 'motion_cost')
            or row['method'] != result.objective_mode or row['iterations'] != steps
            or len(steps) != 1 or not 0 <= steps[0] <= report['max_iterations']
            or meta['interval_backend'] != report['backend']
            or meta['interval_derivatives'] != ('global' if dwell else 'implicit-sx')
            or not 0 <= result.primal_residual <= report['tolerance']):
        raise ValueError('Inconsistent strict handover solve')
    if dwell:
        if (np.any(result.v) or not np.all(result.q == result.q[0])
                or not np.all(result.dt == result.dt[0])
                or row.get('dwell_block_sizes') != [len(result.dt)]
                or meta.get('dwell_block_sizes') != [len(result.dt)]
                or any(not np.all(a == a[0]) for a in (result.tau, *result.impulses.values()))):
            raise ValueError('Incorrectly reconstructed handover dwell')
    else:
        cito = bool(meta['structure']['unresolved_cells'])
        expected = cito and report['backend']=='ipopt' and report['config'].get('cito_small_barrier', False)
        if (row.get('small_barrier',False) != expected or not meta.get('pmi_analytic_work') or not meta.get('fixed_sites')
                or meta.get('pmi_work_form', 'direct') != ('bounded-projection' if cito else 'direct')
                or meta.get('pmi_integration_scale', 1.) != (100. if cito else 1.)
                or list(meta['normal_gap_Ns_m']) != [1.e-8]
                or list(meta['friction_work_Nm']) != [1.e-10 if cito else 1.e-8]
                or result.friction_speed_smoothing != (1.e-9 if cito else 1.e-6)):
            raise ValueError('Missing centered PMI handover settings')


def optimize_lift(p,backend,folder,budget=600., *, strict_pmi=False):
    settings=replace(scenario_solver_settings(solver_cpu_seconds=budget),interval_backend=backend)
    if strict_pmi:
        if backend not in ('ipopt', 'ci-ddp-merit'):
            raise ValueError('Strict PMI requires IPOPT or CI-DDP merit')
        settings = strict_settings(replace(settings, interval_derivatives='implicit-sx',
            pmi_analytic_work=True, interval_policy='compact', max_iterations=240, options={**settings.options,
            'ipopt.mu_strategy':'monotone', 'ipopt.mu_init':1.e-6}))
    update = 'contact_pmi_scc_centered' if strict_pmi else 'contact_coordinate_midpoint'
    keys=lift_keys(p)
    times=[x['time'] for x in p.case.data['keyframes'][:4]]
    report=dict(backend=backend,intervals=[],planned=False,source=p.source,config=p.config,budget=budget,
                support=p.case.data.get('fixed_support',{}).get('model','Panda'))
    if hasattr(p,'target_record'):
        report['target_realization']=p.target_record
    if strict_pmi:
        report.update(strict=True, configuration_update=update, tolerance=settings.tolerance,
                      derivatives=settings.interval_derivatives, max_iterations=settings.max_iterations)
    if p.config.get('shared_tool'):
        report['support_tools']=[p.case.data[k] for k in ('mobile_support_tool','external_support_tool')]
    sys=p.system
    for k,(q0,q1,n) in enumerate(zip(keys,keys[1:],p.config['steps'])):
        print('Start',k,flush=True)
        cpu,wall=process_time(),perf_counter()
        h=(times[k+1]-times[k])/n
        contacts=lift_contacts(p,k,n)
        row=dict(index=k,steps=n,passed=False)
        report['intervals'].append(row)
        try:
            dwell = strict_pmi and lift_dwell(q0, q1, contacts, n)
            if dwell:
                if p.config.get('precheck_dwell',False):
                    feasibility=dwell_feasibility(p,q0,contacts)
                    row['dwell_feasibility']=feasibility
                    # Numerical failure or inconclusive status falls through
                    # to the original NLP. Never lower the requested reserve.
                    if feasibility['status']=='PrimalInfeasible':
                        row.update(error='Infeasible static contact and joint effort constraints',
                                   total_cpu_s=process_time()-cpu,total_wall_s=perf_counter()-wall)
                        report['stopped_at_infeasible_dwell']=k
                        break
                from .resting_trajectory import resting_interval
                result, _, _ = resting_interval(p, SimpleNamespace(q=q0), SimpleNamespace(q=q1),
                    contacts, h*n, n, settings, configuration_update=update, timings=row)
            else:
                cito = strict_pmi and bool(interval_structure(contacts,n)['unresolved_cells'])
                profile = replace(settings, pmi_work_form='bounded-projection', pmi_tight_work=True,
                                  pmi_integration_scale=100.) if cito else settings
                if cito and backend == 'ipopt' and p.config.get('cito_small_barrier', False):
                    profile = replace(profile, options=small_barrier(profile.options))
                    row['small_barrier'] = True
                seed=initial(p,k,q0,q1,n,h,contacts)
                result=solve_cito(sys,q0,q1,contacts,steps=n,duration=h*n,dt_bounds=(.01,1.),
                    initial=seed,desired_object_poses=[pose_matrix(q[sys.object_q]) for q in seed.q],
                    Kp=np.eye(3)*500,kR=50.,Q_tau=np.diag(.01/sys.effort**2),duration_weight=.1,
                    Q_v=np.eye(sys.nv)*p.config["velocity_weight"],configuration_update=update,
                    chart_reconstruction_limit=p.config['chart_reconstruction_limit_rad'],
                    eliminate_endpoint_redundancy=True,exact_sticking_velocity=True,
                    friction_speed_model='huber_norm',kinematic_tolerance=1e-5,relaxations=(1e-8,),
                    friction_speed_smoothing=1e-9 if cito else 1e-6,
                    friction_relaxations=(1e-10 if cito else 1e-8,),velocity_relaxations=(0.,),
                    settings=profile,timings=row)
            if strict_pmi:
                row.update(iterations=result.continuation['motion_iterations'], method=result.objective_mode)
                check_lift_pmi(report, row, result, dwell)
            check=validate_interval(p,result,contacts,audit_work=strict_pmi)
            row['independent']=check
            if not check['passed'] or np.max(abs(result.q[[0,-1]]-[q0,q1]))>2e-5:
                raise RuntimeError('Independent interval validation failed')
            save_interval(folder/f'interval{k}.npz',result,row['initial_sha256'])
            row.update(objective=result.objective,primal=result.primal_residual,passed=True,
                       structure=result.continuation['structure'])
        except Exception as exc:
            row['error']=f'{type(exc).__name__}: {exc}'
        row.update(total_cpu_s=process_time()-cpu,total_wall_s=perf_counter()-wall)
        print(k,row['passed'],row.get('objective'),row.get('error','')[:170],flush=True)
        write_json(folder/'planning.json',report)
    report['planned']=len(report['intervals'])==3 and all(r['passed'] for r in report['intervals'])
    if report['planned']:
        report['objective']=sum(r['objective'] for r in report['intervals'])
    report['total_cpu_s']=sum(r['total_cpu_s'] for r in report['intervals'])
    report['total_wall_s']=sum(r['total_wall_s'] for r in report['intervals'])
    write_json(folder/'planning.json',report)
    return report
