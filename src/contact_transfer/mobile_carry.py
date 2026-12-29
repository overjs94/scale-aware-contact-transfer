"""Straight-line whole-body carry with a fixed panel path and two maintained tools.

The handover and placement remain separate stages. Planar rolling is reduced to
one longitudinal coordinate. Joint efforts are eliminated by inverse dynamics.
"""
from dataclasses import dataclass, replace
from pathlib import Path
from time import process_time
import xml.etree.ElementTree as ET

import casadi as ca
import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation

from .contacts import contact_basis
from .system import reserved_effort
from .mobile_panel import base_reference, object_reference, targets, planning_contact_bounds
from .optimization import SolverSettings, solve
from .urdf import origin


@dataclass
class Drive:
    times: np.ndarray
    x: np.ndarray
    speed: np.ndarray
    acceleration: np.ndarray
    ground: np.ndarray
    audit: dict

    def __post_init__(self):
        self.curve = CubicHermiteSpline(self.times, self.x, self.speed, extrapolate=False)

    def active(self, t):
        return self.times[0] <= t <= self.times[-1]

    def save(self, path):
        np.savez_compressed(path, time=self.times, x=self.x, speed=self.speed,
                            acceleration=self.acceleration, ground=self.ground)


def ground_model(case, mesh_dir):
    """Map two wheel forces and two trailing normal loads to generalized forces."""
    robot = case.floating
    tree = ET.parse(case.rby.path)
    mobile = tree.find('mobile')
    _, radius = map(float, mobile.get('params').split())
    q = np.r_[0., 0., 0., 0., 0., 0., 1., case.ready]
    columns, sites, wheels = [], [], []
    for name in mobile.get('joints').split():
        joint = robot.tree.by_name[name]
        wheels.append(case.rby.joint_names.index(name))
        centre = robot.fk(q, joint.child)[:3, 3]
        if abs(centre[2]-radius) > 1e-6:
            raise ValueError('Expected a level drive axle')
        offset = np.array([0., 0., -radius])
        sites.append(centre+offset)
        J = robot.jacobian(q, joint.child, 'world_aligned')
        columns.append(J.T @ np.vstack((np.cross(offset, np.eye(3)).T, np.eye(3))))
    front = np.hstack(columns)
    # The fixed chassis contact points are taken from the lowest vertices
    # of the actual collision meshes used in the native scene.
    rear = []
    for col in tree.find(f"link[@name='{robot.tree.root}']").findall('collision'):
        mesh = col.find('geometry/mesh')
        if mesh is None:
            continue
        path = Path(mesh_dir) / Path(mesh.get('filename')).name
        xyz = np.array([line.split()[1:4] for line in path.read_text().splitlines()
                        if line.startswith('v ')], float)
        R, p = origin(col)
        xyz = (xyz*np.fromstring(mesh.get('scale','1 1 1'), sep=' ')) @ R.T + p
        low = xyz[:, 2].min()
        if low <= 0:
            x,y,_ = xyz[xyz[:, 2] < low+1e-5].mean(axis=0)
            rear.append([x, y, 0.])
    if len(rear) != 2 or len(wheels) != 2:
        raise ValueError('This drive reduction requires two wheels and two chassis supports')
    from .mobile_panel import SKID_MU
    skid = np.array([-SKID_MU, 0., 1.])
    for point in sorted(rear, key=lambda v: v[1]):
        sites.append(point)
        columns.append(np.r_[np.cross(point, skid), skid, np.zeros(case.rby.n)][:, None])
    G = np.hstack(columns)
    # A rolling wheel contact performs no virtual work on the drive coordinate.
    roll = np.zeros(robot.nv)
    roll[3] = 1.
    roll[6+np.array(wheels)] = -1./radius
    if np.max(abs(roll @ front)) > 1e-9:
        raise ValueError('Unsupported drive geometry or rolling direction')
    return wheels, radius, G, np.asarray(sites)


def _frames(plan, t):
    pose,v,a = object_reference(plan.case, t)
    rotation = Rotation.from_quat(pose[3:]).as_matrix()
    frames = targets(plan.case, t, plan.source)[:2]
    axes = []
    for group in ('edge_grip', 'under_right'):
        j = plan.source['source_group_ids'].index(group)
        axes.append(rotation @ contact_basis(plan.source['target_normals'][j]))
    # Convert the panel inverse dynamics to world axes at the panel origin.
    required = plan.case.panel.inverse_dynamics(pose,v,a)
    return frames, axes, pose[:3], np.r_[rotation@required[:3], rotation@required[3:]]


def _robot_map(case, wheels, radius):
    moving = [i for i,name in enumerate(case.rby.joint_names)
              if name.startswith('torso_') or '_arm_' in name]
    B = np.zeros((case.rby.n, 1+len(moving)))
    B[wheels,0] = -1./radius
    B[moving,1:] = np.eye(len(moving))
    return moving, B


def _state(x, v, a, q, dq, ddq, cat):
    return (cat(x,0,0,0,0,0,1,q), cat(0,0,0,v,0,0,dq), cat(0,0,0,a,0,0,ddq))


def _balance(robot, state, loads):
    q,v,a = state
    tau = robot.inverse_dynamics(q,v,a)
    for name,w in zip(('tip_right','tip_left'), loads):
        tau = tau - robot.jacobian(q, name, 'world_aligned').T @ w
    return tau


def drive_bounds(cfg, config, efforts):
    """Tracking headroom applies to effort and contact bounds, never cost weights."""
    r = config.get('tracking_reserve', {})
    minimum,grip = planning_contact_bounds(cfg,r)
    return reserved_effort(efforts,r.get('effort_fraction',0.)),minimum,grip


def optimize_carry(plan, config, *, mesh_dir=Path('.cache/rby1'), settings=None):
    """Return a new plan. No optimized panel pose is ever prescribed in physics."""
    begin = process_time()
    c = plan.case
    d = c.data
    cfg = d['optimization']
    weights = config['weights']
    if not all(np.isfinite(x) and x > 0 for x in [config['wheel_mu'],config['base_deviation_m'],
                                                 config['posture_deviation_rad'],*weights.values()]):
        raise ValueError('Expected finite positive drive settings')
    ix = np.flatnonzero((plan.times>=d['base_start']) & (plan.times<=d['base_end']))
    times = plan.times[ix]
    if (len(ix)<3 or times[0]!=d['base_start'] or times[-1]!=d['base_end']
            or not np.allclose(np.diff(times),times[1]-times[0])):
        raise ValueError('Require a uniform grid containing both carry endpoints')
    h = times[1]-times[0]
    n = c.rby.n
    wheels,radius,G,sites = ground_model(c,mesh_dir)
    ref = plan.q[ix[0],:n].copy()
    moving,B = _robot_map(c, wheels, radius)
    ref[wheels] = 0.
    path = np.array([base_reference(c,t)[0][0] for t in times])
    if not np.allclose(plan.q[ix,:n],ref+np.outer(path,B[:,0]),atol=1e-7):
        raise ValueError('Expected the stationary upper-body initialization')
    rob = c.floating.symbolic()
    opt = ca.Opti()
    size = B.shape[1]
    count = len(times)
    # Piecewise cubic with continuous velocity and acceleration. Only the
    # panel path is fixed in world space. The drive and upper body move jointly.
    X, V, A = (opt.variable(size,count) for _ in range(3))
    opt.subject_to(X[:,0]==0)
    opt.subject_to(X[:,-1]==np.r_[d['base_distance'],np.zeros(size-1)])
    opt.subject_to(V[:,0]==0)
    opt.subject_to(V[:,-1]==0)
    opt.subject_to(ca.vec(V[:,1:]-V[:,:-1]-h*(A[:,1:]+A[:,:-1])/2)==0)
    opt.subject_to(ca.vec(X[:,1:]-X[:,:-1]-h*V[:,:-1]-h*h*(2*A[:,:-1]+A[:,1:])/6)==0)
    opt.set_initial(X[0,:],path[None,:])
    opt.set_initial(V[0,:],np.gradient(path,h)[None,:])
    opt.set_initial(A[0,:],np.gradient(np.gradient(path,h),h)[None,:])
    limit = np.minimum(d['control']['base_speed_max'],radius*min(c.rby.velocity[wheels]))
    opt.subject_to(opt.bounded(0, V[0,1:-1], limit))
    # Bound the inner Bezier coefficient of each quadratic velocity segment.
    opt.subject_to(opt.bounded(0,V[0,:-1]+h*A[0,:-1]/2,limit))
    dist = config['base_deviation_m']
    angle = config['posture_deviation_rad']
    opt.subject_to(opt.bounded(-dist,X[0,:]-path[None,:],dist))
    opt.subject_to(opt.bounded(-angle,ca.vec(X[1:,:]),angle))
    lo, hi, speed = c.rby.lower[moving], c.rby.upper[moving], c.rby.velocity[moving]
    Q = ca.repmat(ca.DM(ref),1,count)+B@X
    DQ, DDQ = B@V, B@A
    # Bound the whole spline by its control polygon.
    for y in (Q, Q[:,:-1]+h*DQ[:,:-1]/3, Q[:,1:]-h*DQ[:,1:]/3):
        opt.subject_to(opt.bounded(ca.repmat(ca.DM(lo),1,y.size2()),y[moving,:],
                                   ca.repmat(ca.DM(hi),1,y.size2())))
    for y in (DQ,DQ[:,:-1]+h*DDQ[:,:-1]/2):
        bound = ca.repmat(ca.DM(speed),1,y.size2())
        opt.subject_to(opt.bounded(-bound,y[moving,:],bound))
    weight = c.floating.gravity(np.r_[0,0,0,0,0,0,1,ref])[5]
    nominal = np.array([0.,0.,.25,0.,0.,.25,.25,.25])
    efforts = c.rby.effort.copy()
    efforts[wheels] = np.minimum(efforts[wheels],d['control']['wheel_effort'])
    caps,minimum,grip = drive_bounds(cfg,config,efforts)
    wrenches, torques, ground = [], [], []
    cost = 0.
    for i,t in enumerate(times):
        state = _state(X[0,i],V[0,i],A[0,i],Q[:,i],DQ[:,i],DDQ[:,i],ca.vertcat)
        frames, axes, centre, demand = _frames(plan,t)
        loads = []
        force = ca.DM(demand)
        for j,name in enumerate(('tip_right','tip_left')):
            target = frames[j]
            if i not in (0,count-1):
                T = rob.fk(state[0],name)
                R = target[:3,:3].T @ T[:3,:3]
                opt.subject_to(T[:3,3] == target[:3,3])
                opt.subject_to(ca.vertcat(R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1])==0)
                opt.subject_to(ca.trace(R)>=1)
            w = opt.variable(6 if j==0 else 3)
            basis = axes[j]
            seed = plan.reactions[ix[i],j]
            if j==0:
                opt.set_initial(w,np.r_[basis.T@seed[:3],basis.T@seed[3:]])
                opt.subject_to(opt.bounded(-grip,w,grip))
                world = ca.vertcat(basis@w[:3],basis@w[3:])
            else:
                opt.set_initial(w,basis.T@seed[3:])
                opt.subject_to(opt.bounded(minimum,w[2],cfg['point_normal_max']))
                opt.subject_to(ca.sumsqr(w[:2]) <= (cfg['point_mu']*w[2])**2)
                world = ca.vertcat(ca.DM.zeros(3),basis@w)
            loads.append(world)
            force = force + ca.vertcat(world[:3]+ca.cross(target[:3,3]-centre,world[3:]),world[3:])
        opt.subject_to(force==0)
        reaction = opt.variable(8)
        opt.set_initial(reaction,nominal)
        for j in (0,3):
            opt.subject_to(ca.sumsqr(reaction[j:j+2]) <= (config['wheel_mu']*reaction[j+2])**2)
        opt.subject_to(reaction[[2,5,6,7]]>=0)
        tau = _balance(rob,state,loads) - G@(weight*reaction)
        opt.subject_to(tau[:6]/weight==0)
        opt.subject_to(opt.bounded(-1,tau[6:]/caps,1))
        torques.append(tau[6:])
        ground.append(weight*reaction)
        wrenches.append(ca.vertcat(*loads))
        cost += (weights['base_tracking']*ca.sumsqr((X[0,i]-path[i])/dist)
                 + weights['posture']*ca.sumsqr(X[1:,i]/angle)
                 + weights['joint_velocity']*ca.sumsqr(V[1:,i])
                 + weights['joint_acceleration']*ca.sumsqr(A[1:,i])
                 + weights['base_acceleration']*ca.sumsqr(A[0,i])
                 + weights['effort']*ca.sumsqr(tau[6:]/efforts)
                 + weights['reaction']*(20*ca.sumsqr(loads[0][:3])
                                        +.001*sum(ca.sumsqr(w[3:]) for w in loads))
                 + weights['ground']*ca.sumsqr(reaction-nominal))
    opt.minimize(h*cost)
    settings = settings or SolverSettings(options={'expand':False,'ipopt.max_cpu_time':300.})
    solution, residual = solve(opt,settings)
    def read(value):
        return np.asarray(solution.value(value)).T
    q, v, a, world, tau = [x.copy() for x in (plan.q,plan.v,plan.a,plan.reactions,plan.torque)]
    q[ix,:n],v[ix,:n],a[ix,:n] = read(Q),read(DQ),read(DDQ)
    world[ix,:2] = read(ca.horzcat(*wrenches)).reshape(count,2,6)
    tau[ix,:n] = read(ca.horzcat(*torques))
    drive = Drive(times,read(X[0,:]),read(V[0,:]),read(A[0,:]),read(ca.horzcat(*ground)),{})
    out = replace(plan,q=q,v=v,a=a,reactions=world,torque=tau,drive=drive,
                  residual=max(plan.residual,residual))
    drive.audit.update(solver=settings.backend,objective=float(solution.value(opt.f)),cpu_s=process_time()-begin,
                       primal=residual,nodes=count,variables=opt.nx,constraints=opt.ng,settings=config,
                       support_points_m=sites.tolist(),max_base_deviation_m=float(max(abs(path-drive.x))),
                       max_torso_change_rad=float(abs(q[ix,:n]-ref)[:,[j for j,name in enumerate(c.rby.joint_names)
                                                  if name.startswith('torso_')]].max()),
                       max_arm_change_rad=float(abs(q[ix,:n]-ref)[:,c.arm_indices].max()))
    drive.audit.update(validate_drive(out,mesh_dir=mesh_dir))
    return out


def validate_drive(plan, *, mesh_dir=Path('.cache/rby1')):
    """Reconstruct the drive, tool loads and actuator balance with Pinocchio."""
    drive, c = plan.drive, plan.case
    d = c.data
    cfg = d['optimization']
    n = c.rby.n
    wheels,radius,G,_ = ground_model(c,mesh_dir)
    idx = np.flatnonzero((plan.times>=d['base_start']) & (plan.times<=d['base_end']))
    if not np.array_equal(plan.times[idx],drive.times):
        raise ValueError('Drive timestamps do not cover carry')
    b = drive.audit['settings']
    limits = c.rby.effort.copy()
    limits[wheels] = np.minimum(limits[wheels],d['control']['wheel_effort'])
    caps,minimum,grip = drive_bounds(cfg,b,limits)
    checks = {}
    def check(name, values):
        values = np.asarray(values)
        if not np.isfinite(values).all():
            raise ValueError(f'Nonfinite {name}')
        checks[name] = float(max(checks.get(name,0.),values.max()))
    check('endpoints',abs(np.r_[drive.x[0],drive.x[-1]-d['base_distance'],drive.speed[[0,-1]]]))
    check('base_acceleration', abs(drive.curve(drive.times,2)-drive.acceleration))
    h = np.diff(drive.times)
    check('forward_speed', -drive.speed)
    check('speed_limit',drive.speed-d['control']['base_speed_max'])
    check('base_curve',abs(drive.curve(drive.times)-drive.x))
    check('speed_curve',abs(drive.curve(drive.times,1)-drive.speed))
    q,v,a = (arr[idx,:n] for arr in (plan.q,plan.v,plan.a))
    check('spline_velocity',abs(np.diff(v,axis=0)-h[:,None]*(a[1:]+a[:-1])/2))
    check('spline_position',abs(np.diff(q,axis=0)-h[:,None]*v[:-1]-h[:,None]**2*(2*a[:-1]+a[1:])/6))
    check('rolling',abs(q[:,wheels]*radius+drive.x[:,None]))
    check('rolling_velocity',abs(v[:,wheels]*radius+drive.speed[:,None]))
    check('rolling_acceleration',abs(a[:,wheels]*radius+drive.acceleration[:,None]))
    check('velocity',abs(v)-c.rby.velocity)
    check('effort',abs(plan.torque[idx,:n])-caps)
    moving = [j for j,name in enumerate(c.rby.joint_names) if name.startswith('torso_') or '_arm_' in name]
    check('upper',q[:,moving]-c.rby.upper[moving])
    check('lower',c.rby.lower[moving]-q[:,moving])
    check('posture',abs(q[:,moving]-q[0,moving])-b['posture_deviation_rad'])
    check('drive_corridor',abs(drive.x-[base_reference(c,t)[0][0] for t in drive.times])-b['base_deviation_m'])
    check('posture_closure',abs(q[-1,moving]-q[0,moving]))
    check('stopped',abs(v[[0,-1]][:,moving]))
    # Check the control polygon independently of the symbolic constraints.
    # A cubic's derivative is quadratic, with one inner control point.
    mid = v[:-1]+.5*h[:,None]*a[:-1]
    check('velocity_polygon',abs(mid)-c.rby.velocity)
    base_mid = drive.speed[:-1]+.5*h*drive.acceleration[:-1]
    check('forward_polygon',-base_mid)
    check('speed_polygon',base_mid-d['control']['base_speed_max'])
    for knot in (q[:-1]+h[:,None]*v[:-1]/3, q[1:]-h[:,None]*v[1:]/3):
        check('upper_polygon',knot[:,moving]-c.rby.upper[moving])
        check('lower_polygon',c.rby.lower[moving]-knot[:,moving])
    check('external_support',abs(plan.reactions[idx,2]))
    for i,k in enumerate(idx):
        state = (np.r_[drive.x[i],0.,0.,0.,0.,0.,1.,q[i]],
                 np.r_[0.,0.,0.,drive.speed[i],0.,0.,v[i]],
                 np.r_[0.,0.,0.,drive.acceleration[i],0.,0.,a[i]])
        frames,axes,origin_world,total = _frames(plan,plan.times[k])
        loads = plan.reactions[k,:2]
        for j,name in enumerate(('tip_right','tip_left')):
            T = c.floating.fk(state[0],name)
            check('tool_pose',abs(T-frames[j]))
            m,f = loads[j,:3],loads[j,3:]
            total += np.r_[m+np.cross(T[:3,3]-origin_world,f),f]
            flocal = axes[j].T @ f
            if j:
                check('point',np.r_[abs(m),minimum-flocal[2],flocal[2]-cfg['point_normal_max'],
                       np.linalg.norm(flocal[:2])-cfg['point_mu']*flocal[2]])
            else:
                check('gripper',abs(np.r_[axes[j].T@m,flocal]) - grip)
        check('panel_balance',abs(total))
        f = drive.ground[i]
        check('ground_normal',-f[[2,5,6,7]])
        for j in (0,3):
            check('ground_friction',np.linalg.norm(f[j:j+2])-b['wheel_mu']*f[j+2])
        effort = _balance(c.floating,state,loads) - G @ f
        check('chassis_balance',abs(effort[:6]))
        check('joint_balance',abs(effort[6:]-plan.torque[k,:n]))
    if max(checks.values()) > 2e-5:
        raise RuntimeError(f'Independent carry check failed {checks}')
    return dict(independent_residuals=checks,minimum_effort_margin_Nm=float(
        np.min(limits-abs(plan.torque[idx,:n]))),minimum_ground_normal_N=float(
        drive.ground[:,[2,5,6,7]].min()),independent_passed=True)
