"""Numerical and timing-contract tests for the optional point controller."""

import os
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.allocation_worker import AllocationWorker
from contact_transfer.embodiments import load
from contact_transfer.full_execution import allocation_schedule
from contact_transfer.hybrid_control import HybridSelection, HybridTorqueImpedance
from contact_transfer.point_cycle import PointBatch, PointCycle
from contact_transfer.robot import Robot
from contact_transfer.rolling_pmi import rolling_loads

NATIVE = pytest.mark.skipif(os.getenv("CT_TEST_EIGEN") != "1", reason="Opt-in native build")


def test_object_observer_matches_independent_pin_calls():
    robot = load("franka_panda", floating_base=True)
    rng = np.random.default_rng(14)
    q = robot.integrate(robot.neutral(), rng.normal(size=robot.nv))
    v = rng.normal(size=robot.nv)
    frames = ("panda_link8", "panda_link4")
    maps, M, b = robot.observer_terms(q, v, frames)
    for frame in frames:
        T, J = maps[frame]
        np.testing.assert_array_equal(T, robot.fk(q, frame))
        np.testing.assert_array_equal(J, robot.jacobian(q, frame, "world_aligned"))
    np.testing.assert_array_equal(M, robot.mass(q))
    np.testing.assert_array_equal(b, robot.bias(q, v))


def test_owner_uses_declared_pair_and_direction():
    c = object.__new__(PointCycle)
    c._channels = {}
    c._channel_specs = (("a_tool_collision_", {"panel"}), ("b_tool_collision_", {"lid"}))
    assert c._channel(["a_tool_collision_0", "panel"]) == -1
    assert c._channel(["lid", "b_tool_collision_0"]) == 2
    assert c._channel(["b_tool_collision_0", "panel"]) == 0
    assert c._channel(["jig", "panel"]) == 0


@NATIVE
def test_contact_sign_moment_shift_and_filter_history():
    servo = HybridTorqueImpedance(load("franka_panda"), "panda_link8", midpoint=True, backend="eigen")
    batch = PointBatch([servo], [0.5])
    rows = [[1, 1, 0, 0, 0, 0, 1, 0, 4, 0], [-1, 0, 0, 0, 0, 0, 1, 0, 2, 0]]
    np.testing.assert_array_equal(batch.filter(rows, [[0, 0, 0]]), [[0, 0, 2, 0, 1, 0]])
    np.testing.assert_array_equal(batch.filter([], [[1, 0, 0]]), [[0, 0, 0.5, 0, 0.5, 0]])
    with pytest.raises(ValueError):
        batch.filter([[2] + [0] * 9], [[0, 0, 0]])


@NATIVE
def test_batch_mixed_width_torque_math_matches_individual_controllers():
    # UR5e is a six-coordinate numerical test of the ABI only.
    # Its position-control hardware adapter does not call this predictor.
    robots = [(load("ur5e"), "tool0"), (load("franka_panda"), "panda_link8")]

    def controllers():
        return [
            HybridTorqueImpedance(r, f, midpoint=True, mass_root=True, backend="eigen") for r, f in robots
        ]

    single = controllers()
    batch = PointBatch(controllers(), [1, 1])
    rng = np.random.default_rng(17)
    for k in range(16):
        state = rng.normal(size=(5, batch.width))
        if k % 2:
            state[2] = state[0] + 1.0e-4
        measured, desired = rng.normal(size=(2, 2, 6))
        R = Rotation.random(2, random_state=rng).as_matrix()
        normal = [int(k % 3 == 0), int(k % 3 != 0)]
        expected = []
        for j, (s, sl) in enumerate(zip(single, batch.slices)):
            s.selection = HybridSelection.normal() if normal[j] else HybridSelection(np.zeros(6))
            expected.append(
                s.command(
                    *state[:, sl],
                    reaction_desired=desired[j],
                    reaction_measured=measured[j],
                    contact_rotation_world=R[j],
                    dt=0.001,
                )
            )
        tau = batch.step(state, desired, measured, R, normal, 0.001)
        np.testing.assert_array_equal(tau, np.concatenate(expected))
        for s, t in zip(single, batch.servos):
            np.testing.assert_array_equal(s.integral, t.integral)
            assert s.diagnostics() == t.diagnostics()
    saved = [s.integral.copy() for s in batch.servos]
    R[1] = np.zeros((3, 3))
    with pytest.raises(RuntimeError, match="status 1"):
        batch.step(state, desired, measured, R, normal, 0.001)
    for i, s in enumerate(batch.servos):
        np.testing.assert_array_equal(s.integral, saved[i])


class DummyCycle:
    def solve_allocation(self, q, v, ad, planned, active):
        self.allocated = planned + q[0] + self.disturbance[0] + self.object_state[0][0]
        self.allocation_logs.append({"accepted": self.accept, "time": self.t})


def controller():
    c = DummyCycle()
    path = Path(__file__).resolve().parents[1] / "src/contact_transfer/scenarios/mobile_panel/panel.urdf"
    c.problem = NS(
        task_definition=NS(object=Robot(path, floating_base=True)), robots=(load("franka_panda"),)
    )
    c.dt = 0.001
    c.policy = NS(allocation_dt_s=0.01, online_allocation=True, allocation_profile="compliant")
    c.t = 0.0
    c.last_active = None
    c.allocated = None
    c.allocation_logs = []
    c.object_state = (np.array([1.0]),)
    c.disturbance = np.array([3.0])
    c.accept = True
    return c


def test_worker_snapshots_and_invalidates_before_delivery():
    c = controller()
    worker = AllocationWorker(c, 5)
    try:
        robot = worker.problem.robots[0]
        assert robot.model is not c.problem.robots[0].model
        assert robot.data is not c.problem.robots[0].data
        assert worker.problem.task_definition.object.data is not c.problem.task_definition.object.data
        a = np.array([2.0])
        args = (c, a, a, a, a, (True,))
        worker.poll(c, ("active", False))
        assert worker.request(*args)[0] == 2.0
        a[0] = 9.0
        c.disturbance[0] = 10.0
        c.object_state[0][0] = 2.0
        with pytest.raises(RuntimeError, match="Overlapping"):
            worker.request(*args)
        c.t = 0.004
        worker.poll(c, ("active", False))
        assert c.allocated is None
        c.t = 0.005
        worker.poll(c, ("active", False))
        assert c.allocated[0] == 8.0
        c.t = 0.010
        worker.request(*args)
        c.t = 0.015
        worker.poll(c, ("active", True))
        assert c.allocated is None
        c.accept = False
        worker.request(*args)
        c.t = 0.020
        worker.poll(c, ("active", True))
        assert c.allocated is None
        worker.request(*args)
    finally:
        worker.close(c)
    report = worker.report(c.allocation_logs)
    assert (report["submitted"], report["applied"], report["discarded"], report["rejected"]) == (
        4,
        1,
        2,
        2,
    )
    assert [r["discarded"] for r in c.allocation_logs] == [None, "scope_changed", None, "execution_ended"]


@pytest.mark.parametrize("lag", [-1, True, 0, 10, 1.5])
def test_invalid_worker_lag(lag):
    with pytest.raises(ValueError):
        AllocationWorker(controller(), lag)
    if lag != 0:
        with pytest.raises(ValueError):
            with allocation_schedule(controller(), lag):
                pass


def test_unsupported_controller_and_bad_wrenches():
    with pytest.raises(ValueError):
        PointBatch([NS(native=None)], [1.0])
    for bad in ([1, 2], [[np.inf] * 6], [[0] * 5]):
        with pytest.raises(ValueError):
            rolling_loads(None, verify_vertices=bad)


def test_saturation_reversal_matches_python_and_native():
    # The large synthetic pose jump used to oscillate between opposite torque
    # limits for the six-DOF numerical model. Keep the original 12-step budget.
    robot = load("ur5e")
    solvers = ["python"]
    if os.getenv("CT_TEST_EIGEN") == "1":
        solvers.append("eigen")
    servos = [
        HybridTorqueImpedance(robot, "tool0", backend=s, midpoint=True, mass_root=True) for s in solvers
    ]
    rng = np.random.default_rng(17)
    for k in range(16):
        state = rng.normal(size=(5, 13))
        if k % 2:
            state[2] = state[0] + 1.0e-4
        measured, desired = rng.normal(size=(2, 2, 6))
        R = Rotation.random(2, random_state=rng).as_matrix()
        commands = []
        for s in servos:
            s.selection = HybridSelection.normal() if k % 3 == 0 else HybridSelection(np.zeros(6))
            commands.append(
                s.command(
                    *state[:, :6],
                    reaction_desired=desired[0],
                    reaction_measured=measured[0],
                    contact_rotation_world=R[0],
                    dt=0.001,
                )
            )
            assert s.last["impulse_residual"] <= 1.0e-11
            assert s.last["iterations"] <= 12
            if k in (12, 14):
                assert s.last["saturated"]
        np.testing.assert_allclose(commands[0], commands[-1], atol=1.0e-7, rtol=0.0)


def test_rolling_vertices_keep_nominal_plan(tmp_path, monkeypatch):
    if not Path(".cache/rby1/base_collision_9.obj").exists():
        pytest.skip("RBY drive meshes required")
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    import json
    from dataclasses import replace

    from benchmark_rolling_force import pulse_for
    from run_rolling_pmi import ROOT, seed

    plan = seed(ROOT / "mobile", tmp_path)
    vertices = [[0, 0, 0, 0, sign, 0] for sign in (1, -1)]
    loads = rolling_loads(plan, verify_vertices=vertices)
    assert loads.checks["vertex_checks"] == 2 * loads.checks["cells"]
    assert loads.checks["max_vertex_residual"] <= 1.0e-7
    nominal = json.loads(Path("docs/validation/pmi-target/mobile/audit.json").read_text())
    assert replace(plan, rolling=loads).plan_id() == nominal["plan_id"]
    for sign in (-1, 1):
        p = pulse_for(plan, sign)
        assert p.scale(p.start + 0.25) == pytest.approx(1.0)
        assert p.force_world_N == (0.0, float(sign), 0.0)
