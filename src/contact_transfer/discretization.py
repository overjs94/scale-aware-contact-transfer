"""Named Sec. IV discretizations. Kinematics and force quadrature are distinct."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Scheme:
    average_velocity: bool
    chart: bool = False
    midpoint_dynamics: bool = False
    passive: bool = False
    joint_secant: bool = False
    mass_root: bool = False
    direct_sylvester: bool = False
    midpoint_contact: bool = False
    centered: bool = False
    analytic_rigid_work: bool = False


SCHEMES = {
    'independent_se3': Scheme(False),
    'independent_midpoint': Scheme(True),
    'implicit_midpoint': Scheme(True, midpoint_dynamics=True),
    'contact_coordinate_post_step': Scheme(False, chart=True),
    'contact_coordinate_midpoint': Scheme(True, chart=True),
    'contact_implicit_midpoint': Scheme(True, chart=True, midpoint_dynamics=True),
    'contact_pmi': Scheme(True, chart=True, midpoint_dynamics=True, passive=True),
    'contact_pmi_root': Scheme(True, chart=True, midpoint_dynamics=True,
                               passive=True, mass_root=True),
    'contact_pmi_root_sylvester': Scheme(True, chart=True, midpoint_dynamics=True,
                                           passive=True, mass_root=True, direct_sylvester=True),
    'contact_pmi_scc': Scheme(True, chart=True, midpoint_dynamics=True, passive=True,
                              mass_root=True, direct_sylvester=True, midpoint_contact=True),
    'contact_pmi_scc_centered': Scheme(True, chart=True, midpoint_dynamics=True, passive=True,
                                       mass_root=True, midpoint_contact=True, centered=True),
    'contact_pmi_secant': Scheme(True, chart=True, midpoint_dynamics=True,
                                 passive=True, joint_secant=True),
}
# Older local experiments with explicit, bounded object-root defects.
UPDATES = {**SCHEMES, 'grasp_consistent': Scheme(False),
           'grasp_consistent_midpoint': Scheme(True)}


def scheme(name):
    if name not in UPDATES:
        raise ValueError(f'Unknown configuration update {name!r}')
    return UPDATES[name]


def resting_update(name):
    """A dwell or a released retreat has no moving closed-chain chart."""
    s = scheme(name)
    if s.passive:
        return name
    if s.midpoint_dynamics:
        return 'implicit_midpoint'
    return 'independent_midpoint' if s.average_velocity else 'independent_se3'


def force_state(system, q, qn, v, vn, h, rule):
    """Midpoint on each free SE(3), arithmetic mean on arm joints."""
    if not rule.midpoint_dynamics:
        return q, v
    vm = (v+vn)/2
    qm = system.integrate(q,h*vm/2)
    for arm,sl in zip(system.robots,system.q_slices):
        joints = slice(sl.start+(7 if arm.floating_base else 0),sl.stop)
        qm[joints] = (q[joints]+qn[joints])/2
    if rule.joint_secant:
        # Chart-dependent scalar joints are reconstructed at the knots.
        # Only their actual increments are conjugate to the commanded torques.
        # Independent joints already satisfy this relation at feasibility.
        # Base twists stay in the tangent space, never difference quaternions.
        for arm,qs,vs in zip(system.robots,system.q_slices,system.v_slices):
            j = slice(qs.start+(7 if arm.floating_base else 0), qs.stop)
            u = slice(vs.start+(6 if arm.floating_base else 0), vs.stop)
            vm[u] = (qn[j]-q[j])/h
    return qm, vm


# Cutoff is in joules (twice midpoint kinetic energy). A separate work
# residual is mandatory even when the velocity direction is undefined.
ZERO_POWER = 1e-12


def _mean_rotation_coefficient(t2):
    """Continuous coefficient of [theta]^2 in the midpoint-frame mean rotation."""
    import casadi as ca
    t = ca.sqrt(ca.fmax(t2,1.e-12))
    return ca.if_else(t2<1.e-4,1/24-t2/1920+t2**2/322560,
                      (1-ca.sin(t/2)/(t/2))/(t*t))


def rigid_work_defect(body, q, qm, vm, h):
    """Gravity work error over a constant body twist, without subtracting energies.

    Requires a free rigid body with no independent joints and a midpoint
    obtained by a half step. The kinetic difference cancels identically.
    The average rotation relative to the midpoint is I + c [h omega]^2.
    Keep the off-manifold term because the NLP differentiates in ambient
    quaternion coordinates, even at a unit quaternion.
    """
    import casadi as ca
    from .lie import skew, _coefficients
    if not body.floating_base or body.nv != 6:
        raise ValueError('Analytic gravity work requires an unarticulated free body')
    omega, linear = vm[:3], vm[3:6]
    theta = h*omega
    K = skew(theta)
    t2 = ca.sumsqr(theta)
    c = _mean_rotation_coefficient(t2)
    # R(q) - delta I is homogeneous and composes with unit rotations.
    # The remaining delta I contributes through the SE(3) translation.
    delta = 1-ca.sumsqr(q[3:7])
    world = body.gravity(ca.DM([0,0,0,0,0,0,1]))
    d = ca.vertcat(-t2*omega, K@(K@linear))
    _, B, C = _coefficients(t2)
    correction = ca.vertcat(-omega, (B*K+C*K@K)@linear)
    return h*(c*ca.dot(body.gravity(qm)-delta*world,d)+delta*ca.dot(world,correction))


def body_impulse(body, q, qn, v, vn, qm, vm, h, rule):
    """Gonzalez-type work correction in the body's mass metric.

    Forces other than gravity (including contacts and viscous loads) are
    external ports. Never use their work to rescale the inertial impulse.
    """
    import casadi as ca
    mass = body.mass(qm)
    impulse = mass@(vn-v)+h*body.bias(qm,vm)
    if rule.passive:
        mv = mass@vm
        scale = ca.dot(vm,mv)
        if rule.analytic_rigid_work and body.floating_base and body.nv == 6:
            defect = rigid_work_defect(body,q,qm,vm,h)
        else:
            defect = body.energy(qn,vn)-body.energy(q,v)-ca.dot(vm,impulse)
        divisor = ca.if_else(scale>ZERO_POWER,scale,1.)
        impulse += mv*ca.if_else(scale>ZERO_POWER,defect/divisor,0.)
    return impulse


def principal_root(n):
    """Implicit SPD square root, differentiable via the Sylvester equation.

    Newton from a positive scalar multiple of I commutes with the SPD input.
    Solve just the upper triangle of the symmetric residual. Derivatives are
    implicit, not derivatives of the iteration count or of eigenvectors.
    """
    import casadi as ca
    sp = ca.Sparsity.upper(n)
    values = ca.SX.sym('values',sp.nnz())
    M = ca.SX.sym('inertia',n,n)
    S = ca.triu2symm(ca.SX(sp,values))
    F = ca.Function('root_equation',[values,M],[ca.triu(S@S-M).nz[:]])
    newton = ca.rootfinder('principal','newton',F,dict(abstol=2.e-13,abstolStep=1.e-15,
                         max_iter=40,line_search=False,linear_solver='lapacklu'))
    x = ca.MX.sym('M',n,n)
    seed = ca.project(ca.MX.eye(n),sp).nz[:]*ca.sqrt(ca.trace(x)/n)
    sol = ca.triu2symm(ca.MX(sp,newton(seed,x)))
    return ca.Function('root',[x],[sol],{'never_inline':True})


def sylvester_rate(S, C):
    """Solve for the symmetric rate in independent upper-triangular entries.

    Build the linear operator X -> S X + X S once, without differentiating
    the implicit root a third time to assemble a Lagrangian Hessian.
    """
    import casadi as ca
    sp = ca.Sparsity.upper(S.size1())
    packed = ca.SX.sym('packed',sp.nnz())
    R = ca.triu2symm(ca.SX(sp,packed))
    A = ca.Function('sylvester',[packed],[ca.jacobian(ca.triu(R@R).nz[:],packed)])
    # Branched tools can have structurally zero entries. Keep them in the
    # same packed positions as the symmetric unknown and the operator.
    rhs = ca.project(C+C.T,sp).nz[:]
    x = ca.solve(A(ca.project(S,sp).nz[:]),rhs,'lapacklu')
    return ca.triu2symm(ca.MX(sp,x))


def root_arm_kernel(arm, *, retreat=False, direct_sylvester=False, centered=False, lifted=False, separate_work=False):
    """IJRR (36)-(40) with nonlinear gravity and an optional symmetric extension."""
    import casadi as ca
    if arm.floating_base or arm.nv!=arm.nq:
        raise ValueError('Mass-root arm transcription requires fixed-base scalar joints')
    n = arm.nv
    q,qn,v,vn,h = args = [ca.MX.sym(k,d) for k,d in
                          (('q',n),('qn',n),('v',n),('vn',n),('h',1))]
    root = principal_root(n)
    M, Mn = arm.mass(q), arm.mass(qn)
    R, Rn = root(M), root(Mn)
    if lifted:
        if not centered or retreat:
            raise ValueError('Implicit arm sensitivities require the centered moving kernel')
        # Use exactly the same primal root and speed. Only differentiation
        # treats the two symmetric roots and w as independent local inputs.
        sp = ca.Sparsity.upper(n)

        def upper(matrix):
            return ca.project(matrix, sp).nz[:]

        speed = ca.solve((R+Rn)/2, (R@v+Rn@vn)/2, 'lapacklu')
        auxiliary = ca.Function('auxiliary', args, [ca.vertcat(upper(R), upper(Rn), speed)])
        a, b = ca.MX.sym('a', sp.nnz()), ca.MX.sym('b', sp.nnz())
        R, Rn = (ca.triu2symm(ca.MX(sp, u)) for u in (a, b))
        w = ca.MX.sym('w', n)
    z,zn = R@v,Rn@vn
    zm = (z+zn)/2
    B = (R+Rn)/2 if centered else R
    if lifted:
        residual = ca.vertcat(upper(R@R-M), upper(Rn@Rn-Mn), B@w-zm)
    else:
        w = ca.solve(B,zm,'lapacklu')
    if centered:
        # B*dS+dS*B = (M_next-M)/h for dS=(Rn-R)/h, even when the
        # two roots do not commute. Retain only the power-free part.
        # For scalar joints, bias - partial_q E = (C-C.T) w at
        # fixed w. One energy gradient avoids differentiating a dense
        # Christoffel matrix through the mass-root solve.
        x,u = ca.SX.sym('x',n),ca.SX.sym('u',n)
        gyro = ca.Function('gyro',[x,u],[arm.bias(x,u)-ca.gradient(arm.energy(x,u),x)])
        A = B@((Rn-R)/h)
        skew_w = (gyro((q+qn)/2,w)-(A-A.T)@w)/2
    else:
        C = arm.coriolis(q,v)
        Rdot = sylvester_rate(R,C) if direct_sylvester else ca.jtimes(R,q,v)
        skew_w = (C-R@Rdot)@w
    # For the released-arm subproblem suppress off-manifold displacement
    # defects near rest. At feasibility qn=q+h*w exactly.
    hi = q+h*w if retreat else qn
    g = arm.gravity((q+hi)/2)
    zero = ca.DM.zeros(n)
    gap = arm.energy(hi,zero)-arm.energy(q,zero)-h*ca.dot(g,w)
    norm = ca.dot(zm,zm)
    correction = ca.if_else(norm>ZERO_POWER,gap/ca.if_else(norm>ZERO_POWER,norm,1.),0.)
    impulse = B@(zn-z+zm*correction)+h*(g+skew_w)
    extra = []
    if separate_work:
        if not centered or retreat:
            raise ValueError('Lifted work requires centered moving PMI')
        # Return the work direction, twice the midpoint kinetic energy and
        # the missing gravity work. The NLP supplies the scalar coefficient.
        impulse = B@(zn-z)+h*(g+skew_w)
        extra = [ca.vertcat(B@zm, norm, gap)]
    if lifted:
        return auxiliary, ca.Function('arm_equations', args+[ca.vertcat(a,b,w)],
                                      [impulse, w, residual, *extra])
    return ca.Function('root_arm',args,[impulse,w,*extra],{'never_inline':True})


def mechanical_impulse(system, q, qn, v, vn, qm, vm, h, rule, *, arm_stage=None):
    """Unforced left hand side. Keep independent bodies energetically separate."""
    import casadi as ca
    if not rule.passive:
        return system.mass(qm)@(vn-v)+h*system.bias(qm,vm)
    if not system.articulated_object:
        raise ValueError('Contact PMI requires a URDF object with energy evaluation')
    # All object coordinates are independently integrated. Off the feasible
    # manifold a trial qn can have O(1) height error at nearly zero speed.
    # Do not divide that error by kinetic energy in the work correction.
    # The independent Pinocchio gate still measures the actual endpoint.
    energy_end = system.integrate(q,h*vm) if rule.midpoint_contact else qn
    def block(body, qs, vs):
        return body_impulse(body,q[qs],energy_end[qs],v[vs],vn[vs],qm[qs],vm[vs],h,rule)
    parts = []
    for r,qs,vs in zip(system.robots,system.q_slices,system.v_slices):
        if rule.mass_root:
            inputs = [q[qs], qn[qs], v[vs], vn[vs], h]
            if arm_stage is None:
                kernel = root_arm_kernel(r,direct_sylvester=rule.direct_sylvester,centered=rule.centered)
                inertial,speed = kernel(*inputs)
            else:
                inertial,speed = arm_stage(r, inputs)
            parts.append(inertial)
            vm[vs] = speed
        else:
            parts.append(block(r,qs,vs))
    obj,oq,ov = system.object,system.object_q,system.object_v
    if hasattr(obj,'bodies'):
        for name,body in obj.bodies.items():
            qs,vs = obj.q_slices[name],obj.v_slices[name]
            parts.append(block(body,slice(oq.start+qs.start,oq.start+qs.stop),
                              slice(ov.start+vs.start,ov.start+vs.stop)))
    else:
        parts.append(block(obj,oq,ov))
    result = ca.vertcat(*parts)
    if system.object_passive_bias is not None:
        result[ov] += h*system.object_passive_bias(qm[oq],vm[ov])
    if system.external_load is not None:
        result -= h*system.external_load(qm,vm)
    return result


def midpoint_kernel(system, contacts, rule, *, separate_work=False):
    """Share one stage function and its derivatives across shooting cells."""
    import casadi as ca
    q,qn,v,vn,h = args = [ca.MX.sym(name,n) for name,n in (
        ('q',system.nq),('qn',system.nq),('v',system.nv),('vn',system.nv),('h',1))]
    qm,vm = force_state(system,q,qn,v,vn,h,rule)
    extra = []

    def arm_stage(arm, inputs):
        momentum, w, port = root_arm_kernel(arm, centered=True, separate_work=True)(*inputs)
        extra.append(port)
        return momentum, w

    if separate_work and not rule.centered:
        raise ValueError('Lifted work requires centered PMI')
    inertia = mechanical_impulse(system,q,qn,v,vn,qm,vm,h,rule,
                                 arm_stage=arm_stage if separate_work else None)
    # Keep midpoint pose kinematics separate from the implicit mass-root
    # derivative graph. Only the transformed speed is needed from that solve.
    outputs = [vm] if rule.mass_root else [c.geometry(system,qm)[1] for c in contacts]
    return ca.Function('midpoint',args,[inertia,*outputs,*extra],{'never_inline':True})


def rigid_plane_port(system, contact):
    """Only a fixed world plane against a single free rigid body."""
    return (contact.robot_index is None and contact.capability.kind=='P'
            and getattr(contact,'environment_robot_index',None) is None
            and not hasattr(contact,'other_frame')
            and system.object_q.stop-system.object_q.start==7
            and system.object_v.stop-system.object_v.start==6)


def averaged_plane_map(system, contact, center, speed, h, J):
    """Integrate a material point's work map over a constant body twist.

    The mean rotation relative to the midpoint is I + c [theta]^2.
    Express the rotation vector in the same fixed basis as J and p.
    """
    import casadi as ca
    from .lie import skew
    omega = system.angular_jacobian_object(center,contact.object_frame)@speed
    theta = ca.DM(contact.basis()).T@(h*omega)
    t2 = ca.sumsqr(theta)
    c = _mean_rotation_coefficient(t2)
    K = skew(theta)
    return J+c*(K@(K@J))
