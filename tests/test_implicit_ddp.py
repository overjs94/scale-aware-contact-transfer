"""The recursion must solve the same linearization as the monolithic KKT."""
import numpy as np
import pytest
from scipy import sparse

def _direction(backend):
    import os
    from contact_transfer.optimization import SolverSettings
    if backend == 'ci-ddp-aligator' and not os.environ.get('CT_ALIGATOR_LIBRARY'):
        pytest.skip('Optional Aligator bridge not configured')
    if backend == 'pdip-qdldl':
        pytest.importorskip('qdldl')
    return SolverSettings(interval_backend=backend).for_interval()[1]


@pytest.mark.parametrize('backend', ['ci-ddp', 'ci-ddp-prox', 'ci-ddp-merit', 'sparse-kkt', 'ci-ddp-aligator', 'pdip-qdldl'])
def test_hard_terminal_riccati_matches_full_kkt(backend):
    from contact_transfer.proximal_lq import DUAL_SHIFT
    rng = np.random.default_rng(861)
    states = np.arange(10).reshape(5, 2)
    controls = np.arange(10, 14).reshape(4, 1)
    W = np.eye(14)
    E = np.zeros((12, 14))
    E[:2, :2] = E[-2:, 8:10] = np.eye(2)
    for i, u in enumerate(controls):
        idx = np.r_[states[i], u, states[i+1]]
        h = rng.normal(size=(5, 5))
        W[np.ix_(idx, idx)] += h.T @ h
        E[2+2*i:4+2*i, idx] = [[1, 1, .5, -1, 0], [0, 1, 1, 0, -1]]
    b = rng.standard_normal(26)
    shift = 0 if backend == 'ci-ddp' else DUAL_SHIFT
    expected = np.linalg.solve(np.block([[W, E.T], [E, -shift*np.eye(12)]]), -b)
    rows = np.split(np.arange(12), [4, 6, 8])
    step, dual = _direction(backend).direction(states, controls, rows, sparse.csr_matrix(W),
                                  b[:14], sparse.csr_matrix(E), b[14:], start=0, reg=0.)
    np.testing.assert_allclose(np.r_[step, dual], expected, atol=1e-10)


def _small_problem(nonlocal_row=False, cse=False, backend=None):
    import casadi as ca
    from contact_transfer.implicit_ddp import ImplicitDDP
    from contact_transfer.optimization import SolverSettings

    op = ca.Opti()
    n = 6
    q,v = op.variable(1,n+1),op.variable(1,n+1)
    u,h = op.variable(1,n),op.variable(n)
    bound = op.parameter()
    op.set_value(bound,2.)
    op.subject_to(op.bounded(.9,h,1.1))
    op.set_initial(h,1.)
    op.subject_to(q[0]==0)
    op.subject_to(q[-1]==1)
    op.subject_to(v[0]==0)
    op.subject_to(v[-1]==0)
    if nonlocal_row:
        op.subject_to(q[1]+q[-1]<=3)
    ends, cost = [],0
    for k in range(n):
        op.subject_to(op.bounded(-bound,u[k],bound))
        op.subject_to(q[k+1]-q[k]==v[k+1])
        op.subject_to(v[k+1]-v[k]==u[k])
        cost += u[k]**2+.1*h[k]
        ends.append(op.nx)
    op.minimize(cost)
    solver = ImplicitDDP(common_subexpressions=cse) if backend is None else backend
    solver.fields = (q, v, u, h)
    sol, residual = solver(op,q,v,u,h,{}, {},ends,SolverSettings(tolerance=1e-6))
    return solver,sol,residual


def test_cse_preserves_decision_and_independent_residual():
    a, sa, ra = _small_problem()
    b, sb, rb = _small_problem(cse=True)
    assert max(ra, rb) < 1e-6
    for x, y in zip(a.fields[:4], b.fields[:4]):
        np.testing.assert_allclose(sa.value(x), sb.value(y), atol=1e-7)


@pytest.mark.parametrize('backend', ['ci-ddp-prox', 'ci-ddp-merit', 'sparse-kkt', 'ci-ddp-aligator', 'pdip-qdldl'])
def test_proximal_kernel_solves_full_problem_and_measured_restart(backend):
    a, sa, ra = _small_problem()
    b, sb, rb = _small_problem(backend=_direction(backend))
    assert b.backend_name == backend and max(ra, rb) < 1e-6
    for x, y in zip(a.fields[:4], b.fields[:4]):
        np.testing.assert_allclose(sa.value(x), sb.value(y), atol=1e-6)
    q, v, u, h = b.fields[:4]
    measured = [sb.value(q)[2]+.015, sb.value(v)[2]-.02]
    updated, residual = b.solve(2, measured)
    assert residual < 1e-6
    np.testing.assert_allclose(updated.value(u)[:2], sb.value(u)[:2], atol=1e-12)
    np.testing.assert_allclose(updated.value(h), sb.value(h), atol=1e-8)
    assert updated.value(q)[-1] == pytest.approx(1.)


def test_unavailable_aligator_never_substitutes_solver(monkeypatch):
    from contact_transfer.optimization import SolverSettings, SolverUnavailableError
    monkeypatch.delenv('CT_ALIGATOR_LIBRARY', raising=False)
    with pytest.raises(SolverUnavailableError):
        SolverSettings(interval_backend='ci-ddp-aligator').for_interval()


@pytest.mark.parametrize("filtered",[False,True])
def test_feedback_solves_remaining_controls_without_nlpsol(monkeypatch,filtered):
    import casadi as ca

    def forbidden(*args, **kwargs):
        raise AssertionError('No Opti solve allowed')
    monkeypatch.setattr(ca.Opti,'solve',forbidden)
    solver,sol,residual = _small_problem()
    solver.feedback_filter = filtered
    Q,V,U,H,_,_ = solver.fields
    assert residual < 1e-6
    assert sol.value(Q)[-1] == pytest.approx(1.)
    assert np.max(np.abs(sol.value(H)-.9)) < 2e-5
    measured = [sol.value(Q)[2]+.015,sol.value(V)[2]-.02]
    updated, residual = solver.solve(2,measured)
    assert residual < 1e-6
    assert updated.value(Q)[2] == pytest.approx(measured[0])
    assert updated.value(V)[2] == pytest.approx(measured[1])
    np.testing.assert_allclose(updated.value(U)[:2],sol.value(U)[:2],atol=1e-12)
    assert np.linalg.norm(updated.value(U)[2:]-sol.value(U)[2:])>1e-3
    np.testing.assert_allclose(updated.value(H),sol.value(H),atol=1e-12)
    assert updated.value(Q)[-1] == pytest.approx(1.)
    assert abs(updated.value(V)[-1])<1e-7


def test_nonlocal_constraints_fail_closed():
    with pytest.raises(ValueError,match='Nonlocal'):
        _small_problem(nonlocal_row=True)


@pytest.mark.parametrize('method', ['ci-ddp', 'ci-ddp-merit'])
def test_direct_dual_arm_cito_bypasses_even_feasibility_ipopt(slider_urdf,monkeypatch,method):
    import contact_transfer.trajectory as trajectory
    from contact_transfer import Robot
    from contact_transfer.contacts import Capability
    from contact_transfer.full_pipeline import scenario_solver_settings
    from contact_transfer.system import MechanicalSystem, RigidObject

    def forbidden(*args,**kwargs):
        raise AssertionError('Unexpected NLP solve')

    monkeypatch.setattr(trajectory,'solve',forbidden)
    robot = Robot(slider_urdf).symbolic()
    system = MechanicalSystem([robot,robot],RigidObject(1.,np.zeros(3),np.eye(3)*.02))
    q = np.r_[-.25,0,.5,.25,0,.5,0,0,.5,0,0,0,1]
    goal = q.copy()
    goal[[2,5,8]] += .03
    cap = Capability.force_gripper([50.]*3)
    contacts = [trajectory.Contact(str(i),[x,0,0],[0,0,-1],cap,robot_index=i,
                                   frame='link2',attached_steps=tuple(range(8)))
                for i,x in enumerate((-.25,.25))]
    direct = _direction(method)
    timings = {}
    result = trajectory.solve_cito(
        system,q,goal,contacts,steps=8,duration=.8,relaxations=(1e-8,),
        eliminate_endpoint_redundancy=True,configuration_update='contact_coordinate_midpoint',
        feasibility_warm_start=True,interval_solver=direct,settings=scenario_solver_settings(100),
        timings=timings)
    assert timings['nx']>8*(system.nq+system.nv+system.nu)
    assert 'feasibility_initialization' not in result.continuation
    assert direct.history[-1]['stop'] in ('acceptable','strict')
    np.testing.assert_allclose(result.q[-1],goal,atol=2e-6)
    assert result.primal_residual < 2e-6
    assert result.gripper_velocity_residual < 2e-6
    assert result.q[4,8]>q[8]
    assert all(np.linalg.norm(a)>0 for a in result.impulses.values())


def test_report_counts_aborts_and_rejects_mismatched_inputs():
    from tools.report_direct_intervals import CASES,METHODS,summarize

    rows = [dict(task=t,method=m,attempted=True,planned=True,executed=m!='ci-mpc',
                 passed=m!='ci-mpc',objective=1.,initial_sha256=t)
            for t in CASES for m in METHODS]
    totals = summarize(rows)['totals']
    assert totals['ci-mpc']==dict(attempted=3,planned=3,executed=0,passed=0)
    assert totals['ipopt']['passed']==3
    with pytest.raises(ValueError,match='duplicate'):
        summarize([*rows,rows[0]])
    rows[-1]['initial_sha256']='different'
    with pytest.raises(ValueError,match='initial_sha256'):
        summarize(rows)


def test_report_compares_measured_suffix_with_last_issued_plan(tmp_path):
    from tools.report_direct_intervals import verify_suffixes

    trajectory = tmp_path / 'initial.npz'
    np.savez(trajectory, q=np.zeros((5,1)), dt=np.ones(4), impulse_a=np.zeros((4,3)))
    updates = []
    for k in (1,2):
        updates.append(dict(knot=k, max_impulse_change=1.))
        data = dict(q=np.zeros((5-k,1)), v=np.zeros((5-k,1)), measurement=np.zeros(2),
                    dt=np.ones(4-k), impulse_a=np.full((4-k,3),float(k)))
        np.savez(tmp_path / f'feedback-{k}.npz', **data)
    checks = verify_suffixes(tmp_path,trajectory,updates)
    assert [entry['max_impulse_change'] for entry in checks] == [1.,1.]
    data['measurement'][0] = .001
    np.savez(tmp_path / 'feedback-2.npz', **data)
    with pytest.raises(ValueError, match='boundary'):
        verify_suffixes(tmp_path,trajectory,updates)


@pytest.mark.parametrize('backend', ['ci-ddp-sx', 'fatrop-ocp'])
def test_structured_backends_preserve_original_solution(backend):
    import casadi as ca
    from contact_transfer.optimization import SolverSettings
    if backend == 'fatrop-ocp' and not ca.has_nlpsol('fatrop'):
        pytest.skip("CasADi built without FATROP")
    _, solver = SolverSettings(interval_backend=backend).for_interval()
    original, ref, _ = _small_problem()
    other, trial, residual = _small_problem(backend=solver)
    assert residual < 2e-6 and solver.backend_name == backend
    for x, y in zip(original.fields[:4], other.fields[:4]):
        np.testing.assert_allclose(ref.value(x), trial.value(y), atol=2e-5)
    with pytest.raises(ValueError, match="Nonlocal"):
        _small_problem(nonlocal_row=True, backend=solver)


@pytest.mark.parametrize('backend', ['ci-ddp-refresh','ci-ddp-cost'])
def test_curvature_checks_true_kkt_and_keeps_endpoints(backend):
    from contact_transfer.optimization import SolverSettings
    a,sa,ra=_small_problem()
    opts=SolverSettings(interval_backend=backend)
    b,sb,rb=_small_problem(backend=opts.for_interval()[1])
    assert b.backend_name==backend
    assert max(ra,rb)<1.e-6
    assert b.history[-1]['stop']=='strict'
    assert max(item.get('curvature_age',0) for item in b.history)<=2
    for x,y in zip(a.fields[:4],b.fields[:4]):
        np.testing.assert_allclose(sa.value(x),sb.value(y),atol=1.e-7)


def test_equilibrated_riccati_handles_redundant_rows_and_frozen_prefix():
    from contact_transfer.proximal_lq import DUAL_SHIFT

    states = np.arange(4)[:, None]
    controls = np.arange(4, 7)[:, None]
    rows = [np.array([], int), np.array([0, 2]), np.array([1, 3, 4])]
    E = np.zeros((5, 7))
    E[0, 1] = 1.
    E[1, [2, 3, 6]] = [1., -1., 1.e-4]
    E[2, [1, 2, 5]] = [1.e3, -1.e3, 2.]
    E[3:, 3] = 1.  # duplicate terminal conditions
    W = np.diag([9., 1., 1.e-5, 4., 9., 1.e4, 1.])
    W[0, 1] = W[1, 0] = 1.  # frozen-state stationarity must be ignored
    g = np.array([1.e10, 1., -1., .3, 1.e10, -.4, 1.])
    e = np.array([.004, 0., -.1, .002, .002])
    solver = _direction('ci-ddp-prox')
    solver.history.append({})
    dx, dy = solver.direction(states, controls, rows, sparse.csr_matrix(W), g,
                              sparse.csr_matrix(E), e, start=1, reg=.01)
    assert np.array_equal(dx[[0, 4]], np.zeros(2))
    active = [1, 2, 3, 5, 6]
    np.testing.assert_allclose((W@dx+.01*dx+g+E.T@dy)[active], 0., atol=1.e-8)
    np.testing.assert_allclose(E@dx+e-DUAL_SHIFT*dy, 0., atol=1.e-8)
    assert solver.history[-1]['linear_primal'] < 1.e-8


def test_riccati_requests_primal_shift_for_negative_free_curvature():
    solver = _direction('ci-ddp-prox')
    args = (np.arange(2)[:, None], [np.array([2])], [np.array([], int)],
            sparse.diags([2., 3., -1.]).tocsr(), np.ones(3),
            sparse.csr_matrix((0, 3)), np.empty(0))
    with pytest.raises(np.linalg.LinAlgError, match='inertia'):
        solver.direction(*args, start=0, reg=0.)
    step, dy = solver.direction(*args, start=0, reg=2.)
    assert dy.size == 0
    np.testing.assert_allclose(step, [-.25, -.2, -1.])
