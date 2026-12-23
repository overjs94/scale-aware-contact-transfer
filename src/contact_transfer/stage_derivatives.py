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


def stage_derivatives(x, p, f, g, kernel, calls):
    """Return IPOPT's jac_g and upper triangular hess_lag, without adding NLP rows.

    Each entry of calls is (inputs, outputs) of the same vector-valued kernel.
    Inputs must be independent of all kernel outputs. They can depend nonlinearly
    on shared knot coordinates, including contact charts and the variable dt.
    """
    if not calls:
        raise ValueError('Expected at least one midpoint call')
    local_jac, pullback = _local_derivatives(kernel)
    inputs = [ca.vertcat(*args) for args, _ in calls]
    outputs = [item for _, result in calls for item in result]
    # Independent placeholders are used only for symbolic differentiation.
    ports = [ca.MX.sym('port', v.sparsity()) for v in outputs]
    outer_f, outer_g = ca.graph_substitute([f, g], outputs, ports)
    combined = ca.vertcat(x, *ports)
    sigma = ca.MX.sym('sigma')
    lam = ca.MX.sym('lambda_g', g.numel())
    jac = ca.jacobian(outer_g, combined)
    hess, grad = ca.hessian(sigma*outer_f + ca.dot(lam, outer_g), combined)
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
