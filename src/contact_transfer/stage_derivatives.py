"""Exact sparse chain rule through independent midpoint calls in a shooting NLP."""
import casadi as ca
import numpy as np


def _local_derivatives(kernel):
    offsets = np.cumsum([0]+[kernel.numel_in(i) for i in range(kernel.n_in())]).tolist()
    z = ca.MX.sym('z', offsets[-1])
    y = ca.vertcat(*kernel.call(ca.vertsplit(z, offsets)))
    lam = ca.MX.sym('lambda', y.numel())
    hess, grad = ca.hessian(ca.dot(lam, y), z)
    return (ca.Function('stage_jac', [z], [ca.jacobian(y, z)]),
            ca.Function('stage_pullback', [z, lam], [hess, grad]))


def _implicit_stage(system, rule, kernel):
    """Expose the centered root and speed equations inside one cell only."""
    from .discretization import force_state, mechanical_impulse, root_arm_kernel

    if not rule.centered or not rule.mass_root or not system.robots:
        raise ValueError('Implicit PMI derivatives require centered mass-root arm dynamics')
    variables, values, residuals = [], [], []
    ports = []
    separate_work = kernel.n_out() > 2
    if kernel.n_out() != 2 + (len(system.robots) if separate_work else 0):
        raise ValueError('Unexpected number of midpoint kernel outputs')

    def arm_stage(arm, inputs):
        solve, equations = root_arm_kernel(arm, centered=True, lifted=True, separate_work=separate_work)
        y = ca.MX.sym('aux', solve.numel_out(0))
        impulse, speed, residual, *port = equations(*inputs, y)
        ports.extend(port)
        variables.append(y)
        values.append(solve(*inputs))
        residuals.append(residual)
        return impulse, speed

    q, qn, v, vn, h = args = kernel.mx_in()
    qm, vm = force_state(system, *args, rule)
    # mechanical_impulse writes each arm's transformed speed into vm and
    # includes all object, passive and external loads from the primal model.
    impulse = mechanical_impulse(system, q, qn, v, vn, qm, vm, h, rule, arm_stage=arm_stage)
    z = ca.vertcat(*args)
    solve = ca.Function('stage_aux', [z], [ca.vertcat(*values)])
    equations = ca.Function('stage_equations', [z, ca.vertcat(*variables)],
                            [ca.vertcat(impulse, vm, *ports), ca.vertcat(*residuals)])
    return solve, equations.expand('stage_sx', {'cse': True})


def _implicit_derivatives(solve, equations):
    """Exact first and contracted second derivatives of F(z,y(z)), G(z,y)=0."""
    z, y = equations.sx_in()
    F, G = equations(z, y)
    joint = ca.vertcat(z, y)
    n = z.numel()
    lam = ca.SX.sym('lambda', F.numel())
    eta = ca.SX.sym('eta', G.numel())
    partials = ca.Function('partials', [z, y], [ca.jacobian(F, joint), ca.jacobian(G, joint)])
    H, grad = ca.hessian(ca.dot(lam, F) + ca.dot(eta, G), joint)
    curvature = ca.Function('curvature', [z, y, lam, eta], [H, grad[:n]])

    z = ca.MX.sym('z', n)
    lam = ca.MX.sym('lambda', F.numel())
    y = solve(z)
    JF, JG = partials(z, y)
    # G_y is block triangular with SPD-root Sylvester operators and the
    # invertible mean root on the diagonal. No inverse is formed.
    A = JG[:, n:]
    Y = ca.solve(A, -JG[:, :n], 'csparse')
    T = ca.vertcat(ca.DM.eye(n), Y)
    eta = ca.solve(A.T, -JF[:, n:].T @ lam, 'csparse')
    H, grad = curvature(z, y, lam, eta)
    return (ca.Function('stage_jac', [z], [JF @ T]),
            ca.Function('stage_pullback', [z, lam], [T.T @ H @ T, grad]))


def _outer_sx(combined, p, f, g, sigma, lam):
    """Scalarize the contact and cost expressions after removing the root solves."""
    outer = ca.Function('outer', [combined, p], [f, g]).expand('outer_sx', {'cse': True})
    s, params = outer.sx_in()
    cost, rows = outer(s, params)
    scale, weights = ca.SX.sym('scale'), ca.SX.sym('weights', rows.numel())
    jac = ca.Function('outer_jac', [s, params], [ca.jacobian(rows, s)])
    H, grad = ca.hessian(scale*cost + ca.dot(weights, rows), s)
    hess = ca.Function('outer_hess', [s, params, scale, weights], [H, grad])
    return jac(combined, p), *hess(combined, p, sigma, lam)


def stage_derivatives(x, p, f, g, kernel, calls, *, implicit_system=None):
    """Return IPOPT's jac_g and upper triangular hess_lag, without adding NLP rows.

    Each entry of calls is (inputs, outputs) of the same vector-valued kernel.
    Inputs must be independent of all kernel outputs. They can depend nonlinearly
    on shared knot coordinates, including contact charts and the variable dt.
    """
    if not calls:
        raise ValueError('Expected at least one midpoint call')
    if implicit_system is None:
        local_jac, pullback = _local_derivatives(kernel)
    else:
        local_jac, pullback = _implicit_derivatives(*_implicit_stage(*implicit_system, kernel))
    inputs = [ca.vertcat(*args) for args, _ in calls]
    outputs = [item for _, result in calls for item in result]
    # Independent placeholders are used only for symbolic differentiation.
    ports = [ca.MX.sym('port', v.sparsity()) for v in outputs]
    outer_f, outer_g = ca.graph_substitute([f, g], outputs, ports)
    combined = ca.vertcat(x, *ports)
    sigma = ca.MX.sym('sigma')
    lam = ca.MX.sym('lambda_g', g.numel())
    if implicit_system is None:
        jac = ca.jacobian(outer_g, combined)
        hess, grad = ca.hessian(sigma*outer_f + ca.dot(lam, outer_g), combined)
    else:
        jac, hess, grad = _outer_sx(combined, p, outer_f, outer_g, sigma, lam)
    n = x.numel()
    jac_blocks, hess_blocks, weights = [], [], []
    size = pullback.numel_in(1)
    for i, z in enumerate(inputs):
        jac_blocks.append(local_jac(z))
        curvature, weight = pullback(z, grad[n+i*size:n+(i+1)*size])
        hess_blocks.append(curvature)
        weights.append(weight)

    # y = K(z(x)). Differentiate each K once per cell, then scatter to the
    # actual decision vector via Z. Hold the adjoints fixed in the last term.
    z = ca.vertcat(*inputs)
    Z = ca.jacobian(z, x)
    w = ca.MX.sym('w', z.numel())
    chart = ca.Function('chart_curvature', [x, p, w], [ca.hessian(ca.dot(w, z), x)[0]])
    Y = ca.diagcat(*jac_blocks) @ Z
    R = ca.vertcat(ca.DM.eye(n), Y)
    J = jac[:, :n] + jac[:, n:] @ Y
    H = (R.T @ hess @ R + Z.T @ ca.diagcat(*hess_blocks) @ Z
         + chart(x, p, ca.vertcat(*weights)))
    J, H = ca.substitute([J, H], ports, outputs)
    return dict(jac_g=ca.Function('jac_g', [x, p], [g, J]),
                hess_lag=ca.Function('hess_lag', [x, p, sigma, lam], [ca.triu(H)]))
