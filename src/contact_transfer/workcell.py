"""Compile fixed stations and disjoint branches of docked robots from URDF.

The task owns its functional groups. A station owns the base transform, locked
ancestor joints and collision model. A slot binds a branch, flange, calibrated
mount, tool and servo. No link lengths or inertial data are synthesized here.
"""

import hashlib
import json
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .robot import Robot


def _fields(row, required, optional=()):
    missing = set(required) - row.keys()
    extra = row.keys() - set(required) - set(optional)
    if missing or extra:
        raise ValueError(f"Workcell missing {sorted(missing)}, unknown {sorted(extra)}")


def _vector(values, size):
    v = np.asarray(values, float)
    if v.shape != (size,) or not np.isfinite(v).all():
        raise ValueError(f"Expected {size} finite coordinates")
    return v


def pose(values):
    v = _vector(values, 6)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", v[3:]).as_matrix()
    T[:3, 3] = v[:3]
    return T


def _origin(j, T):
    o = j.find("origin")
    if o is None:
        o = ET.SubElement(j, "origin")
    o.set("xyz", " ".join(map(str, T[:3, 3])))
    o.set("rpy", " ".join(map(str, Rotation.from_matrix(T[:3, :3]).as_euler("xyz"))))


def _write(root, path, T):
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return Robot(path, base_pose=T)


def _edge(j, side):
    return j.find(side).get("link")


def _below(root, link):
    result = set()
    frontier = {link}
    while frontier:
        children = {_edge(j, "child") for j in root.findall("joint") if _edge(j, "parent") in frontier}
        if result & children:
            raise ValueError("Cycle in station model")
        result.update(children)
        frontier = children
    return result


def _retain(root, links):
    for e in list(root):
        if (
            e.tag == "link"
            and e.get("name") in links
            or e.tag == "joint"
            and all(_edge(e, s) in links for s in ("parent", "child"))
        ):
            continue
        root.remove(e)


def graft_gripper(template, arm, path):
    """Use only the calibrated gripper subtree of the native calibration fixture."""
    fixture = ET.parse(template.path).getroot()
    root = ET.parse(arm.path).getroot()
    adapter = fixture.find("joint[@name='base_mount_fixed']")
    parent = _edge(adapter, "parent")
    selected = _below(fixture, parent)
    if selected & arm.tree.links.keys():
        raise ValueError("Gripper link name conflict")
    for e in fixture:
        if e.tag == "joint" and _edge(e, "child") in selected:
            if _edge(e, "parent") == parent:
                e.find("parent").set("link", "tool_flange")
        elif e.tag != "link" or e.get("name") not in selected:
            continue
        root.append(e)
    return _write(root, path, arm.base_pose)


@dataclass
class Workcell:
    slots: tuple
    mounts: tuple
    floor: float
    identity: str

    def spec(self, index, kind):
        slot = self.slots[index]
        if kind not in slot["tools"]:
            raise ValueError(f"Tool {kind} unavailable on slot {index}")
        return dict(
            model=slot["model"],
            controller=slot["servo"]["mode"],
            servo=slot["servo"],
            station=slot["station"],
            flange=slot["flange"],
            mount=slot["mount"],
            branch=slot.get("branch"),
            posture_hints=slot.get("posture_hints", {}),
            workcell_sha256=self.identity,
        )


def _branch(robot, station_q, row, path):
    root = ET.parse(robot.path).getroot()
    flange = row["flange"]
    if flange not in robot.tree.links:
        raise ValueError("Unknown station flange " + flange)
    T = robot.base_pose
    split = set()
    if type(row.get("removable_hand", False)) is not bool:
        raise ValueError("Invalid removable_hand flag")
    if "branch" in row:
        start = root.find(f"joint[@name='{row['branch']}']")
        if start is None:
            raise ValueError("Unknown branch joint")
        child = _edge(start, "child")
        parent = _edge(start, "parent")
        split = {child} | _below(root, child)
        if flange not in split:
            raise ValueError("Flange outside branch")
        T = robot.fk(station_q, parent)
        _retain(root, split | {parent})
        anchor = root.find(f"link[@name='{parent}']")
        for e in list(anchor):
            anchor.remove(e)
    downstream = _below(root, flange)
    _retain(root, {l.get("name") for l in root.findall("link")} - downstream)
    if row.get("removable_hand", False):
        hand = root.find(f"link[@name='{flange}']")
        for e in list(hand):
            hand.remove(e)
    if root.find("link[@name='tool_flange']") is not None:
        raise ValueError("Reserved flange name")
    ET.SubElement(root, "link", name="tool_flange")
    j = ET.SubElement(root, "joint", name="workcell_mount", type="fixed")
    ET.SubElement(j, "parent", link=flange)
    ET.SubElement(j, "child", link="tool_flange")
    _origin(j, pose(row["mount"]))
    return _write(root, path, T), split


def _fixed(robot, q, removed, path):
    root = ET.parse(robot.path).getroot()
    _retain(root, robot.tree.links.keys() - removed)
    for j in root.findall("joint"):
        if j.get("type") == "fixed":
            continue
        T = np.linalg.inv(robot.fk(q, _edge(j, "parent"))) @ robot.fk(q, _edge(j, "child"))
        j.set("type", "fixed")
        for e in list(j):
            if e.tag not in ("parent", "child", "origin"):
                j.remove(e)
        _origin(j, T)
    return _write(root, path, robot.base_pose)


def configure(task, filename, directory):
    path = Path(filename).resolve()
    out = Path(directory) / "stations"
    out.mkdir(parents=True, exist_ok=True)
    data = json.loads(path.read_text())
    _fields(data, ("version", "models", "servos", "tasks"))
    if type(data["version"]) is not int or data["version"] != 1:
        raise ValueError("Unknown workcell version")
    scene = data["tasks"][task.id]
    _fields(scene, ("floor", "stations", "arms"))
    floor = float(scene["floor"])
    if not np.isfinite(floor):
        raise ValueError("Invalid floor")
    if len(scene["arms"]) != len(task.features):
        raise ValueError("Expected one slot per group")
    arms = []
    seeds = []
    slots = []
    mounts = []
    identity = hashlib.sha256(json.dumps(scene, sort_keys=True).encode())
    robots = {}
    for name, station in scene["stations"].items():
        _fields(station, ("model", "pose"), ("locked",))
        model = data["models"][station["model"]]
        _fields(model, ("urdf", "meshes", "servo_modes"), ("srdf", "exclude_depth", "pedestal"))
        source = (path.parent / model["urdf"]).resolve()
        robot = Robot(source, base_pose=pose(station["pose"]))
        q = robot.neutral()
        for joint, value in station.get("locked", {}).items():
            i = robot.joint_names.index(joint)
            if not robot.lower[i] <= value <= robot.upper[i]:
                raise ValueError("Invalid docked joint angle")
            q[i] = value
        meshes = (path.parent / model["meshes"]).resolve()
        srdf = (path.parent / model["srdf"]).resolve() if model.get("srdf") else None
        if not meshes.is_dir():
            raise ValueError(f"Missing collision meshes at {meshes}")
        identity.update(json.dumps(model, sort_keys=True).encode())
        identity.update(source.read_bytes())
        if srdf:
            identity.update(srdf.read_bytes())
        robots[name] = (robot, q, model, meshes, srdf)
    removed = {}
    usage = {}
    for i, row in enumerate(scene["arms"]):
        _fields(
            row,
            ("station", "flange", "mount", "tools", "servo", "seed"),
            ("branch", "removable_hand", "posture_hints", "retreat_radius_m"),
        )
        name = row["station"]
        station = scene["stations"][name]
        robot, q, model, meshes, srdf = robots[name]
        servo = data["servos"][row["servo"]]
        mode = servo["mode"]
        if mode not in ("position", "torque") or mode not in model["servo_modes"]:
            raise ValueError("Unsupported station controller")
        if mode == "position":
            _fields(servo, ("mode", "kp", "kd", "mobility", "relaxation_s", "travel_m"))
            if any(not np.isfinite(v) or v <= 0 for k, v in servo.items() if k != "mode"):
                raise ValueError("Expected positive servo parameters")
        else:
            _fields(servo, ("mode",))
        identity.update(json.dumps(servo, sort_keys=True).encode())
        if not isinstance(row["tools"], list) or not row["tools"] or set(row["tools"]) - {"P", "G"}:
            raise ValueError("Use calibrated P or G tools")
        arm, split = _branch(robot, q, row, out / f"arm{i}.urdf")
        if name in usage and (not usage[name] or not split or removed[name] & split):
            raise ValueError("Overlapping workcell branches")
        usage[name] = bool(split)
        removed.setdefault(name, set()).update(split)
        if set(station.get("locked", {})) & set(arm.joint_names):
            raise ValueError("Active arm cannot be docked")
        seed = _vector(row["seed"], arm.n)
        if np.any(seed < arm.lower) or np.any(seed > arm.upper):
            raise ValueError("Seed outside joint range")
        if "retreat_radius_m" in row:
            radius = row["retreat_radius_m"]
            if not np.isfinite(radius) or radius <= 0:
                raise ValueError("Expected a positive retreat radius")
        for k, hint in row.get("posture_hints", {}).items():
            if k not in {str(j) for j in range(len(task.keyframes))}:
                raise ValueError("Unknown hint keyframe")
            ref = _vector(hint, arm.n)
            if np.any(ref < arm.lower) or np.any(ref > arm.upper):
                raise ValueError("Hint outside joint range")
        arms.append(arm)
        seeds.append(seed)
        slots.append(
            dict(
                row,
                servo=servo,
                model=station["model"],
                meshes=meshes,
                srdf=srdf,
                depth=model.get("exclude_depth", 0),
                pedestal=model.get("pedestal", False),
            )
        )
    if usage.keys() != robots.keys():
        raise ValueError("Unused station")
    for name, links in removed.items():
        if links:
            robot, q, _, meshes, _ = robots[name]
            body = _fixed(robot, q, links, out / f"body{len(mounts)}.urdf")
            for arm, slot in zip(arms, slots):
                if slot["station"] == name:
                    parent = arm.tree.root
                    if parent == body.tree.root:
                        parent = "urdf_" + parent
                    slot["dock_parent"] = f"dock{len(mounts)}_" + parent
            mounts.append((body, meshes))
    task.workcell = Workcell(tuple(slots), tuple(mounts), floor, identity.hexdigest())
    task.arms = tuple(arms)
    task.seeds = tuple(seeds)
    return task


def mesh_files(directory):
    return {
        p.name: p.resolve()
        for d in (directory, Path(".cache/robotiq_2f85/assets"))
        for p in d.glob("*")
        if p.suffix.lower() in (".obj", ".stl")
    }


def configure_scene(robot, slot, prefix, act, contact):
    from .simulation import _text

    servo = slot["servo"]
    if servo["mode"] == "position":
        for motor in act:
            if not motor.get("name").startswith(prefix):
                continue
            name = motor.get("joint").removeprefix(prefix)
            if name not in robot.joint_names:
                continue
            i = robot.joint_names.index(name)
            limit = robot.effort[i]
            motor.tag = "position"
            motor.attrib.update(
                kp=str(servo["kp"]),
                kv=str(servo["kd"]),
                ctrlrange=_text([robot.lower[i], robot.upper[i]]),
                forcelimited="true",
                forcerange=_text([-limit, limit]),
            )
    if "dock_parent" in slot:
        # The original parent and child are neighbours, even after branch extraction.
        for j in robot.tree.joints:
            if j.parent == robot.tree.root:
                ET.SubElement(contact, "exclude", body1=slot["dock_parent"], body2=prefix + j.child)
    parents = {j.child: j.parent for j in robot.tree.joints}
    if slot["depth"] not in (0, 1, 2):
        raise ValueError("Invalid adjacency depth")
    for child in parents:
        ancestor = child
        for _ in range(slot["depth"]):
            ancestor = parents.get(ancestor)
            if ancestor is None:
                break
            body = "urdf_" + ancestor if ancestor == robot.tree.root else ancestor
            ET.SubElement(contact, "exclude", body1=prefix + body, body2=prefix + child)


class PositionReference:
    """Finite joint PD with inverse-dynamics bias and bounded normal admittance.

    This simulates an inner servo. Its gains are experiment parameters.
    Finger commands are replaced by the existing native jaw controller.
    """

    def __init__(self, robot, frame, indices, servo, selection):
        self.robot = robot
        self.frame = frame
        self.indices = np.asarray(indices, int)
        self.servo = servo
        self.selection = selection
        self.offset = np.zeros(3)
        self.last = {}

    def command(
        self, q, v, qd, vd, ad, *, reaction_desired, reaction_measured, contact_rotation_world, dt
    ):
        s = self.servo
        r = self.robot
        J = r.jacobian(q, self.frame)
        error = reaction_measured[3:] - reaction_desired[3:]
        R = contact_rotation_world
        P = R @ self.selection.force[3:, 3:] @ R.T
        self.offset = (self.offset + dt * s["mobility"] * (P @ error)) / (1 + dt / s["relaxation_s"])
        self.offset /= max(1.0, np.linalg.norm(self.offset) / s["travel_m"])
        i = self.indices
        A = J[:, i]
        correction = A.T @ np.linalg.solve(A @ A.T + 1e-5 * np.eye(6), np.r_[np.zeros(3), self.offset])
        feedforward = r.inverse_dynamics(q, v, ad) - J.T @ reaction_desired
        result = np.zeros_like(q)
        target = qd[i] + correction + (feedforward[i] + s["kd"] * vd[i]) / s["kp"]
        result[i] = np.clip(target, r.lower[i], r.upper[i])
        self.last = dict(saturated=bool(np.any(result[i] != target)))
        return result


def project_reference(robot, frame, target, seed, *, point):
    """Project a nearby Hermite sample using the same constraints as the optimizer.

    Spherical contact fixes position and the tool axis, leaving spin about that
    axis free. Rigid grasps fix the full rotation. All errors are world-aligned.
    Use the bounded nonlinear routines for large or ill-conditioned corrections.
    """
    q = seed.copy()
    for _ in range(10):
        T = robot.fk(q, frame)
        axis = T[:3, 2]
        if point:
            if axis @ target[:3, 2] <= 0:
                break
            rotation = np.cross(axis, target[:3, 2])
        else:
            rotation = Rotation.from_matrix(target[:3, :3] @ T[:3, :3].T).as_rotvec()
        error = np.r_[rotation, target[:3, 3] - T[:3, 3]]
        if np.max(abs(error)) < 1e-10 and np.all(q >= robot.lower) and np.all(q <= robot.upper):
            return q
        J = robot.jacobian(q, frame, "world_aligned")
        if point:
            J[:3] -= np.outer(axis, axis @ J[:3])
        delta = np.linalg.lstsq(J, error, rcond=1e-8)[0]
        if np.max(abs(delta)) > 0.1:
            break
        q = np.clip(q + delta, robot.lower, robot.upper)
    if point:
        from .full_scenario import point_pose_ik

        return point_pose_ik(robot, frame, target[:3, 3], -target[:3, 2], seed)
    from .contracted import numerical_pose_ik

    return numerical_pose_ik(robot, frame, target, seed)


def project_sphere(robot, target, seed, radius, *, mode):
    """Preserve the sphere center at a material site or only the gap for diagnosis.

    Keep the URDF sphere center one radius from the plane. The optimized
    nodes retain their full point constraints. Tangential error and axis tilt
    between nodes must be reported separately from the material-site replay.
    """
    if mode not in ("center", "plane"):
        raise ValueError("Unknown spherical projection")
    normal = target[:3, 2]
    x = seed.copy()
    for _ in range(10):
        center = robot.fk(x, "tool")[:3, 3]
        if mode == "center":
            error = target[:3, 3] - radius * normal - center
            if np.max(abs(error)) < 1e-10:
                return x
            J = robot.jacobian(x, "tool", "world_aligned")[3:]
            step = np.linalg.lstsq(J, error, rcond=1e-8)[0]
        else:
            gap = normal @ (target[:3, 3] - center) - radius
            if abs(gap) < 1e-10:
                return x
            row = normal @ robot.jacobian(x, "tool", "world_aligned")[3:]
            if row @ row < 1e-14:
                break
            step = row * gap / (row @ row)
        x = np.clip(x + step, robot.lower, robot.upper)
    raise RuntimeError("Could not project the sphere center onto its offset plane")
