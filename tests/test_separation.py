"""Native-clock observer, gripper wrench and margin comparison regressions."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from contact_transfer.configuration import load_task_configuration
from contact_transfer.contacts import Capability
from contact_transfer.finger_grasp import FingerGrasp
from contact_transfer.separation import point_correction, separating_speeds


def test_no_force_when_unloaded_or_closing_and_no_extra_gripper_reference():
    p = Capability(normal_max=40.0)
    g = FingerGrasp(0.04, 0.008, 0.012, 0.8, 20.0)
    refs = np.zeros((6, 6))
    refs[:, 5] = [1.0, 0.1, 39.0, 3.0, 10.0, 10.0]
    before = refs.copy()
    got = point_correction(refs, [-0.2, 0.1, 0.1, 0.1, 0.001, 0.2], [p] * 5 + [g], 1500.0)
    np.testing.assert_array_equal(got, [0, 0, 1, 4, 1.5, 0])
    np.testing.assert_array_equal(refs, before)
    with pytest.raises(ValueError):
        point_correction(refs, [np.nan] * 6, [p] * 6, 1500.0)


def test_policy_default_and_invalid_commands():
    task = load_task_configuration("panel")
    assert "separation_damping_Ns_m" not in task.to_dict()["execution"]
    for gain in (np.nan, -1, 2):
        with pytest.raises(ValueError):
            replace(
                task,
                execution=replace(task.execution, online_allocation=False, separation_damping_Ns_m=gain),
            )


def test_contact_row_orientation_and_supported_root_only():
    features = [NS(id=i, frame=i) for i in ("left", "right")]
    obj = NS(v_slices={"left": slice(0, 6), "right": slice(6, 12)})
    p = NS(
        specs=[dict(id="a"), dict(id="b")],
        hardware_capabilities=[Capability()] * 2,
        task_definition=NS(features=features, object=obj),
    )
    env = np.zeros(12)
    env[5] = 50.0
    c = NS(
        problem=p,
        object_state=(env,),
        _geom_names=["a_tool_collision_0", "b_tool_collision_0", "panel", "leg"],
        scene=NS(allowed_by_group={"left": ["panel"], "right": ["leg"]}),
    )
    mj = NS(mjtCone=NS(mjCONE_ELLIPTIC=1))
    model = NS(opt=NS(cone=1))
    data = NS(
        ncon=4,
        contact=[NS(geom=pair, efc_address=i) for i, pair in enumerate([(0, 2), (2, 0), (0, 3), (3, 1)])],
        efc_vel=[-0.001, 0.002, 0.003, 0.004],
    )
    np.testing.assert_equal(separating_speeds(c, mj, model, data), [0.002, 0.0])
    env[11] = 2
    np.testing.assert_equal(separating_speeds(c, mj, model, data), [0.002, 0.004])
    model.opt.cone = 0
    with pytest.raises(ValueError):
        separating_speeds(c, mj, model, data)


def test_world_wrench_moment_shift_and_pad_sign(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    from measure_gripper_loads import accumulate

    t = NS(
        contact_pair=np.array(
            [["arm_left_pad_collision_0", "part"], ["part", "arm_right_pad_collision_0"]]
        ),
        contact_wrench=np.array([[0.0, 0.0, 1.0, 0.0, 2.0, 0.0], [0.0, 0.0, 3.0, 0.0, 3.0, 0.0]]),
        contact_normal=np.array([[0.0, 1.0, 0.0], [0.0, 1.0, 0.0]]),
        contact_position=np.array([[1.0, 0.0, 0.0], [3.0, 0.0, 0.0]]),
    )
    w, jaw = accumulate(t, np.array([0, 0]), np.array([[2.0, 0.0, 0.0]]), "arm", ["part"])
    np.testing.assert_equal(w, [[0.0, 0.0, 7.0, 0.0, 1.0, 0.0]])
    np.testing.assert_equal(jaw, [[2.0, 3.0]])


def test_repeated_finger_socp_validates_original_cones_after_infeasible_tick(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    from measure_gripper_loads import certify

    g = FingerGrasp(0.04, 0.008, 0.012, 0.8, 20.0)
    values = np.zeros((5, 6))
    values[:, 5] = [1.0, -10.0, 50.0, 0.0, 20.0]
    actual = [ok for ok, _ in certify(g, values)]
    assert actual == [g.check(w)["feasible"] for w in values] == [True, True, False, True, True]


def test_component_box_and_actual_orientation_and_gravity_check(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    from benchmark_margin_pairs import make_pulse, utilization

    pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    key = dict(pose=pose, scale=[0.1] * 3 + [1.0] * 3)
    design = dict(keys=dict(on=dict(key, rho=1.5), off=dict(key, rho=1.0)), common_radius=1.0)
    case = dict(u=[1.0] * 6, fraction=0.95, start=2.0, duration=0.5)
    pulse = make_pulse(design, case, "body")

    def check(rot, weight):
        return utilization(rot, np.array([2.25]), pulse, key["scale"], 1.0, weight, np.zeros(3))

    R = Rotation.from_quat([pose[3:]])
    np.testing.assert_allclose(check(R, np.zeros(3)), 0.95)
    with pytest.raises(ValueError):
        check(R, np.array([0, 0, 0.1]))
    with pytest.raises(ValueError):
        check(Rotation.from_euler("z", [0.5]), np.zeros(3))
    with pytest.raises(ValueError):
        make_pulse(design, dict(case, fraction=1.01), "body")
