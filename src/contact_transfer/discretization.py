"""Named Sec. IV discretizations. Kinematics and force quadrature are distinct."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Scheme:
    average_velocity: bool
    chart: bool = False
    midpoint_dynamics: bool = False
    passive: bool = False
    joint_secant: bool = False


SCHEMES = {
    'independent_se3': Scheme(False),
    'independent_midpoint': Scheme(True),
    'implicit_midpoint': Scheme(True, midpoint_dynamics=True),
    'contact_coordinate_post_step': Scheme(False, chart=True),
    'contact_coordinate_midpoint': Scheme(True, chart=True),
    'contact_implicit_midpoint': Scheme(True, chart=True, midpoint_dynamics=True),
    'contact_pmi': Scheme(True, chart=True, midpoint_dynamics=True, passive=True),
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


def mechanical_impulse(system, q, qn, v, vn, qm, vm, h, rule):
    """Unforced left hand side. Keep independent bodies energetically separate."""
    import casadi as ca
    if not rule.passive:
        return system.mass(qm)@(vn-v)+h*system.bias(qm,vm)
    if not system.articulated_object:
        raise ValueError('Contact PMI requires a URDF object with energy evaluation')
    def block(body, qs, vs):
        return body_impulse(body,q[qs],qn[qs],v[vs],vn[vs],qm[qs],vm[vs],h,rule)
    parts = [block(r,qs,vs) for r,qs,vs in zip(system.robots,system.q_slices,system.v_slices)]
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
    jacobians = [c.geometry(system,qm)[1] for c in contacts]
    return ca.Function('midpoint',args,[inertia,*jacobians],{'never_inline':True})
