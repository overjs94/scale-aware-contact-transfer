"""The same adapter must drive native, symbolic and MJCF mechanics."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_scenario import FullProblem, FullTask
from contact_transfer.full_scene import build_scene, check_passive_objects
from contact_transfer.hybrid_control import HybridSelection
from contact_transfer.robot import Robot
from contact_transfer.workcell import PositionReference, pose

ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / "configs/workcells"


def override(tmp_path, name="mixed"):
    cfg = json.loads((PROFILES / (name + ".json")).read_text())
    for model in cfg["models"].values():
        for attr in ("urdf", "srdf", "meshes"):
            if attr in model:
                model[attr] = str((PROFILES / model[attr]).resolve())
            if attr == "meshes" and not Path(model[attr]).exists():
                model["meshes"] = str(tmp_path)
    return cfg


def task_from(tmp_path, cfg, task="panel"):
    f = tmp_path / "test-profile.json"
    f.write_text(json.dumps(cfg))
    return FullTask.load(task, tmp_path / task, workcell=f)


@pytest.mark.parametrize(
    "bad", ["overlap", "controller", "seed", "offset", "name", "gain", "locked", "hint", "radius"]
)
def test_workcell_invalid(tmp_path, bad):
    cfg = override(tmp_path)
    task = cfg["tasks"]["panel"]
    slots = task["arms"]
    if bad == "overlap":
        slots[2] = slots[0]
    if bad == "controller":
        cfg["servos"]["support"] = {"mode": "torque"}
    if bad == "seed":
        slots[0]["seed"].pop()
    if bad == "offset":
        slots[1]["mount"][3] = np.nan
    if bad == "name":
        slots[0]["flange"] = "missing"
    if bad == "gain":
        cfg["servos"]["arm"]["kp"] = 0
    if bad == "locked":
        task["stations"]["dual"]["locked"]["torso_0"] = 20
    if bad == "radius":
        slots[0]["retreat_radius_m"] = -1
    if bad == "hint":
        slots[1]["posture_hints"]["24"] = slots[1]["seed"]
    with pytest.raises(ValueError):
        task_from(tmp_path, cfg)


def test_docked_branches_and_motion_force_sign(tmp_path):
    cfg = override(tmp_path)
    task = task_from(tmp_path, cfg)
    assert replace(task).workcell.identity == task.workcell.identity
    station = cfg["tasks"]["panel"]["stations"]["dual"]
    full = Robot(cfg["models"]["RBY1"]["urdf"], base_pose=pose(station["pose"]))
    q = full.neutral()
    for j, v in station["locked"].items():
        q[full.joint_names.index(j)] = v
    for arm, seed, slot in zip(task.arms, task.seeds, task.workcell.slots):
        if slot["station"] != "dual":
            continue
        idx = [full.joint_names.index(j) for j in arm.joint_names]
        q[idx] = seed
        expected = full.fk(q, slot["flange"]) @ pose(slot["mount"])
        np.testing.assert_allclose(arm.fk(seed, "tool_flange"), expected, atol=1e-10)
        np.testing.assert_allclose(
            arm.jacobian(seed, slot["flange"]), full.jacobian(q, slot["flange"])[:, idx], atol=1e-10
        )
    assert len(task.workcell.mounts) == 1 and task.workcell.mounts[0][0].n == 0
    with pytest.raises(ValueError, match="unavailable"):
        task.workcell.spec(1, "G")
    r = task.arms[1]
    q = task.seeds[1]
    s = task.workcell.slots[1]["servo"]
    servo = PositionReference(r, "tool_flange", range(r.n), s, HybridSelection.normal())
    v = np.zeros(r.n)

    def command(m):
        return servo.command(
            q,
            v,
            q,
            v,
            v,
            reaction_desired=v,
            reaction_measured=m,
            contact_rotation_world=np.eye(3),
            dt=0.001,
        )

    u = command(v)
    np.testing.assert_allclose((u - q) * s["kp"], r.gravity(q), atol=1e-10)
    np.testing.assert_allclose(command([0, 0, 0, 20, 0, 0]), u)
    assert (r.jacobian(q, "tool_flange") @ (command([0, 0, 0, 0, 0, 20]) - u))[-1] > 0
    before = task.workcell.identity
    cfg["tasks"]["panel"]["arms"][0]["mount"][2] = 0.002
    assert task_from(tmp_path, cfg).workcell.identity != before


def test_tool_and_controller_swap(tmp_path):
    cfg = override(tmp_path, "panda")
    cfg["servos"]["position"] = override(tmp_path)["servos"]["arm"]
    row = cfg["tasks"]["panel"]["arms"][0]
    row.update(tools=["G", "P"], servo="position", mount=[0.002, 0, 0, 0, 0, 0.1])
    task = task_from(tmp_path, cfg)
    assert task.workcell.spec(0, "G")["controller"] == "position"
    p = FullProblem.create(task, tmp_path / "build", "PPP")
    q = p.robots[0].neutral()
    T = np.linalg.inv(p.robots[0].fk(q, "panda_link8")) @ p.robots[0].fk(q, "tip")
    np.testing.assert_allclose(T, pose(row["mount"]) @ pose([0, 0, 0.065, 0, 0, 0]), atol=1e-10)


@pytest.mark.parametrize("cell", ["panda", "mixed"])
@pytest.mark.parametrize("task_id", ["panel", "box", "assembly"])
def test_mechanics_across_scenes(tmp_path, cell, task_id, monkeypatch):
    mj = pytest.importorskip("mujoco")
    monkeypatch.chdir(ROOT)
    if not all(
        (ROOT / d).exists()
        for d in (
            ".cache/panda_meshes",
            ".cache/rby1",
            ".cache/rb5_meshes",
            ".cache/robotiq_2f85/assets",
            "outputs/robotiq_2f85/report.json",
        )
    ):
        pytest.skip("upstream collision assets and native jaw calibration required")
    task = FullTask.load(task_id, tmp_path / "task", workcell=PROFILES / (cell + ".json"))
    p = FullProblem.create(task, tmp_path / "build", [s["tools"][0] for s in task.workcell.slots])
    scene = build_scene(p, tmp_path / "scene.xml")
    m = mj.MjModel.from_xml_path(str(scene.path))
    d = mj.MjData(m)
    audit = check_passive_objects(
        m, scene.object_roots.values(), [a["id"] + "_" for a in p.specs if a["kind"] == "G"]
    )
    assert audit["object_equality_constraints_used"] == 0
    for r, spec, frame in zip(p.robots, p.specs, p.frames):
        q = np.array(spec["q_initial"])
        prefix = spec["id"] + "_"
        for name, x in list(zip(r.joint_names, q)) + list(spec["locked_joints"].items()):
            d.qpos[m.joint(prefix + name).qposadr[0]] = x
        mj.mj_forward(m, d)
        idx = [m.joint(prefix + j).dofadr[0] for j in r.joint_names]
        b = d.body(prefix + frame)
        np.testing.assert_allclose(b.xpos, r.fk(q, frame)[:3, 3], atol=1e-7)
        jp = np.zeros((3, m.nv))
        jr = jp.copy()
        mj.mj_jacBody(m, d, jp, jr, b.id)
        np.testing.assert_allclose(
            np.vstack((jr, jp))[:, idx], r.jacobian(q, frame, "world_aligned"), atol=1e-7
        )
        np.testing.assert_allclose(d.qfrc_bias[idx], r.gravity(q), atol=2e-6)
        np.testing.assert_allclose(np.asarray(r.symbolic().gravity(q)).ravel(), r.gravity(q), atol=2e-6)
        for n, effort in zip(r.joint_names, r.effort):
            act = m.actuator(prefix + "motor_" + n)
            if spec["controller"] == "position":
                np.testing.assert_allclose(act.forcerange, [-effort, effort])
                assert act.gainprm[0] == spec["servo"]["kp"]
            else:
                assert act.gainprm[0] == 1


def test_spin_free_projection(tmp_path):
    from contact_transfer.workcell import project_reference

    task = task_from(tmp_path, override(tmp_path))
    arm = task.arms[1]
    q = task.seeds[1]
    original = arm.fk(q, "tool_flange")
    target = original @ pose([0, 0, 0, 0, 0, 1.2])
    np.testing.assert_allclose(
        project_reference(arm, "tool_flange", target, q, point=True), q, atol=1e-10
    )
    new = project_reference(arm, "tool_flange", target, q + 0.0001, point=True)
    actual = arm.fk(new, "tool_flange")
    np.testing.assert_allclose(actual[:3, 2:], target[:3, 2:], atol=1e-8)
    rigid = project_reference(arm, "tool_flange", original, q + 0.0001, point=False)
    np.testing.assert_allclose(arm.fk(rigid, "tool_flange"), original, atol=1e-8)


def test_retreat_audit(tmp_path):
    from contact_transfer.full_validation import retreat_violation

    cfg = override(tmp_path)
    cfg["tasks"]["panel"]["arms"][1]["retreat_radius_m"] = 0.001
    p = FullProblem.create(task_from(tmp_path, cfg), tmp_path / "build", "PPP")
    q = np.concatenate(p.task_definition.seeds)
    states = np.tile(q, (3, 1))
    assert retreat_violation(p, states) == 0
    states[1, p.system.q_slices[1].start] += 0.12
    assert retreat_violation(p, states) > 0.001


@pytest.mark.parametrize("mode", ["center", "plane"])
def test_spherical_plane_gap(tmp_path, mode):
    from contact_transfer.workcell import project_sphere

    p = FullProblem.create(task_from(tmp_path, override(tmp_path)), tmp_path / "build", "PPP")
    r = p.robots[1]
    q = p.task_definition.seeds[1]
    radius = p.specs[1]["point_tool_profile"]["radius_m"]
    T = r.fk(q, "tip").copy()
    normal = T[:3, 2]
    T[:3, 3] += 0.00015 * normal
    projected = project_sphere(r, T, q, radius, mode=mode)
    actual = r.fk(projected, "tool")[:3, 3]
    np.testing.assert_allclose(normal @ (T[:3, 3] - actual), radius, atol=1e-9)
    if mode == "center":
        np.testing.assert_allclose(actual + radius * normal, T[:3, 3], atol=1e-9)


def test_failed_wrench_witness_is_reportable():
    from types import SimpleNamespace as Row

    from contact_transfer.full_assessment import capability_samples

    cap = Row(kind="G", check=lambda w: dict(primal_residual=float("inf"), feasible=False))
    feature = Row(id="grip", frame="base")
    p = Row(task_definition=Row(features=[feature]), specs=[{"id": "arm0"}], hardware_capabilities=[cap])
    key = Row(phase="hold", positions=[np.zeros(3)], rotations=[np.eye(3)])
    ep = Row(
        problem=p, preparation=0, keyframes=[key], phase=lambda t: (0, 0, t), attached=lambda i, t: True
    )
    trace = Row(
        metadata={"timestep": 0.1, "object_names": ["base"]},
        time=np.array([0.0, 0.1]),
        contact_time=np.empty(0),
        object_pose=np.tile([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], (2, 1, 1)),
    )
    result = capability_samples(ep, trace, Row(object_frames={"base": "base"}))
    assert not result["passed"]
    row = result["interfaces"]["grip"]
    assert row["failed_samples"] == row["nonfinite_residual_samples"] == 1
    assert row["maximum_residual"] is None
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize("name", ["mixed", "panda"])
@pytest.mark.parametrize("task_id", ["panel", "box", "assembly"])
def test_published_workcell_integrity(name, task_id):
    from hashlib import sha256

    root = ROOT / "docs/validation/workcells"
    record = json.loads((root / f"{name}-{task_id}.json").read_text())

    def digest(path):
        return sha256(path.read_bytes()).hexdigest()

    assert record["configuration_sha256"] == digest(PROFILES / f"{name}.json")
    directory = root / name / task_id
    assert len(record["keyframes"]) == record["required_keys"]
    keys = []
    for k, row in enumerate(record["keyframes"]):
        path = directory / f"key{k}.npz"
        assert row["key"] == k and row["passed"] and digest(path) == row["file_sha256"]
        with np.load(path, allow_pickle=False) as data:
            keys.append(data["q"])
    assert record["required_transitions"] == len(keys) - 1
    accepted = record["accepted_intervals"]
    assert record["plan_complete"] == (set(map(int, accepted)) == set(range(len(keys) - 1)))
    if not record["plan_complete"]:
        assert record["execution"] is None
    for k in range(len(keys) - 1):
        if str(k) in accepted:
            row = record["attempts"][accepted[str(k)]]
            assert row["independent"] and row["passed"]
            filename = f"interval{k}.npz"
        else:
            row = record["fixed_path_diagnostic"]
            assert not row["passed"] and row["execution"]["diagnostic_only"]
            filename = f"fixed-path{k}.npz"
        path = directory / filename
        assert row["index"] == k and digest(path) == row["solution_sha256"]
        with np.load(path, allow_pickle=False) as data:
            assert np.max(abs(data["q"][[0, -1]] - np.stack(keys[k : k + 2]))) <= 2e-5
    report = record["execution"] or record["fixed_path_diagnostic"]["execution"]
    assert report["engine"] == "mujoco"
    assert report["workcell_sha256"] == record["workcell_sha256"]
    assert not report["object_pose_prescribed"] and report["object_equality_constraints_used"] == 0
