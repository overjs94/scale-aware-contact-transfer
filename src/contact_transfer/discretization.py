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


def root_arm_kernel(arm, *, retreat=False, direct_sylvester=False):
    """Eqs. (36)-(40) in joint power ports. Nonlinear gravity is an extension."""
    import casadi as ca
    if arm.floating_base or arm.nv!=arm.nq:
        raise ValueError('Mass-root arm transcription requires fixed-base scalar joints')
    n = arm.nv
    q,qn,v,vn,h = args = [ca.MX.sym(k,d) for k,d in
                          (('q',n),('qn',n),('v',n),('vn',n),('h',1))]
    root = principal_root(n)
    M = arm.mass(q)
    R,Rn = root(M),root(arm.mass(qn))
    z,zn = R@v,Rn@vn
    zm = (z+zn)/2
    w = ca.solve(R,zm,'lapacklu')
    C = arm.coriolis(q,v)
    # Differentiate S^2=M in the material direction at the LEFT endpoint.
    Rdot = sylvester_rate(R,C) if direct_sylvester else ca.jtimes(R,q,v)
    skew = C-R@Rdot
    # For the released-arm subproblem suppress off-manifold displacement
    # defects near rest. At feasibility qn=q+h*w exactly.
    hi = q+h*w if retreat else qn
    g = arm.gravity((q+hi)/2)
    zero = ca.DM.zeros(n)
    gap = arm.energy(hi,zero)-arm.energy(q,zero)-h*ca.dot(g,w)
    norm = ca.dot(zm,zm)
    correction = ca.if_else(norm>ZERO_POWER,gap/ca.if_else(norm>ZERO_POWER,norm,1.),0.)
    impulse = R@(zn-z+zm*correction)+h*(g+skew@w)
    return ca.Function('root_arm',args,[impulse,w],{'never_inline':True})


def mechanical_impulse(system, q, qn, v, vn, qm, vm, h, rule):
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
            kernel = root_arm_kernel(r,direct_sylvester=rule.direct_sylvester)
            inertial,speed = kernel(q[qs],qn[qs],v[vs],vn[vs],h)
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


def midpoint_kernel(system, contacts, rule):
    """Share one stage function and its derivatives across shooting cells."""
    import casadi as ca
    q,qn,v,vn,h = args = [ca.MX.sym(name,n) for name,n in (
        ('q',system.nq),('qn',system.nq),('v',system.nv),('vn',system.nv),('h',1))]
    qm,vm = force_state(system,q,qn,v,vn,h,rule)
    inertia = mechanical_impulse(system,q,qn,v,vn,qm,vm,h,rule)
    # In (47) and (49) the contact map is evaluated at q_k. The caller
    # already has Jnow, so avoid building unused midpoint Jacobians.
    outputs = [vm] if rule.mass_root else [c.geometry(system,qm)[1] for c in contacts]
    return ca.Function('midpoint',args,[inertia,*outputs],{'never_inline':True})
