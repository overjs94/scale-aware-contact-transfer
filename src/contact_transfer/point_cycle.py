"""Opt-in native point-contact cycle for a fixed-base torque workcell.

Each instance owns its filter, gains and frozen reference. Contact dynamics,
object sensing, allocation and the PMI predictor use the original algorithms.
"""

import ctypes as ct

import numpy as np
from scipy.spatial.transform import Rotation

from .full_execution import FullContactController
from .native_servo import _kernel
from .robot import Robot


class Arm(ct.Structure):
    _fields_ = [
        ("model", ct.c_void_p),
        ("n", ct.c_int),
        ("a", ct.c_int),
        ("idx", ct.c_void_p),
        ("root", ct.c_int),
        ("gains", ct.c_void_p),
        ("input", ct.c_void_p),
        ("output", ct.c_void_p),
    ]


class PointBatch:
    """Batch real, current sensor and servo inputs. No stored trajectory of commands."""

    def __init__(self, servos, alpha):
        self.servos = tuple(servos)
        self.count = n = len(servos)
        if not n or any(getattr(s, "native", None) is None for s in servos):
            raise ValueError("Expected fixed-base Eigen PMI servos")
        self.alpha = np.array(alpha, dtype=np.float64, order="C", copy=True).reshape(n)
        if not np.all((self.alpha > 0) & (self.alpha <= 1)):
            raise ValueError("Invalid filter coefficient")
        self.filtered = np.zeros((n, 6))
        self.sums = np.empty_like(self.filtered)
        self.previous = None
        self.arms = (Arm * n)()
        self.slices = []
        width = 0
        for i, s in enumerate(servos):
            b = s.native
            b.set_gains(s)
            self.arms[i] = Arm(ct.cast(b.model, ct.c_void_p), *b.args[1:])
            self.slices.append(slice(width, width + b.n))
            width += b.n
        self.state = np.empty((5, width))
        self.width = width
        self.observe_fn = _kernel().ct_filter_points
        self.observe_fn.argtypes = [ct.c_int, ct.c_int] + [ct.c_void_p] * 6
        self.observe_fn.restype = ct.c_int
        self.step_fn = _kernel().ct_point_step
        self.step_fn.argtypes = (
            [ct.POINTER(Arm), ct.c_int, ct.c_int] + [ct.c_void_p] * 6 + [ct.c_double, ct.c_void_p]
        )
        self.step_fn.restype = ct.c_int

    def filter(self, rows, origins):
        packed = np.ascontiguousarray(rows, dtype=np.float64).reshape(-1, 10)
        xyz = np.array(origins, dtype=np.float64, order="C", copy=True).reshape(self.count, 3)
        if self.observe_fn(
            self.count,
            len(packed),
            packed.ctypes.data,
            xyz.ctypes.data,
            None if self.previous is None else self.previous.ctypes.data,
            self.alpha.ctypes.data,
            self.filtered.ctypes.data,
            self.sums.ctypes.data,
        ):
            raise ValueError("Invalid point wrench or arm channel")
        self.previous = xyz
        return self.filtered

    def step(self, state, desired, measured, rotations, normal, dt):
        n = self.count
        np.stack(state, out=self.state)
        desired = np.ascontiguousarray(desired, dtype=np.float64).reshape(n, 6)
        measured = np.ascontiguousarray(measured, dtype=np.float64).reshape(n, 6)
        rotations = np.ascontiguousarray(rotations.transpose(0, 2, 1), dtype=np.float64).reshape(n, 9)
        normal = np.ascontiguousarray(normal, dtype=np.int32).reshape(n)
        integral = np.asarray([s.integral for s in self.servos], dtype=np.float64, order="C").reshape(
            n, 6
        )
        tau = np.empty(self.width)
        code = self.step_fn(
            self.arms,
            n,
            self.width,
            self.state.ctypes.data,
            desired.ctypes.data,
            measured.ctypes.data,
            rotations.ctypes.data,
            normal.ctypes.data,
            integral.ctypes.data,
            dt,
            tau.ctypes.data,
        )
        if code:
            raise RuntimeError(f"Native point prediction failed (status {code})")
        for servo, sl in zip(self.servos, self.slices):
            servo.native.commit(servo, self.state[1, sl], 0)
        return tau


class PointCycle(FullContactController):
    """Point-only specialization. Reject incompatible tools, locks and state layouts."""

    def __init__(self, episode, scene):
        super().__init__(episode, scene)
        if any(cap.kind != "P" for cap in self.problem.capabilities) or any(self.fingers):
            raise ValueError("Native point cycle requires point tools without finger joints")
        if any(list(idx) != list(range(r.n)) for idx, r in zip(self.reduced_indices, self.robots)):
            raise ValueError("Native point cycle requires full joint order")
        self.batch = PointBatch(self.servos, self.dt / (self.wrench_filter_s + self.dt))
        self.filtered = self.batch.filtered
        self._channels = {}
        self._channel_specs = tuple(
            (s["id"] + "_tool_collision_", s["allowed_object_geoms"]) for s in self.case.data["arms"]
        )
        self._sample_key = None
        grid = np.arange(round(episode.duration / self.dt) + 1) * self.dt
        local = np.clip(grid - episode.preparation, 0.0, episode.time[-1])
        self._reference = [episode.spline(local, i) for i in range(3)]
        stopped = (grid < episode.preparation) | (grid >= episode.preparation + episode.time[-1])
        for a in self._reference[1:]:
            a[stopped] = 0.0
        for a in self._reference:
            a.flags.writeable = False

    def reference(self, t):
        tick = round(t / self.dt)
        if not 0 <= tick < len(self._reference[0]) or t != tick * self.dt:
            return super().reference(t)
        self.t = t
        return tuple(a[tick] for a in self._reference)

    def _channel(self, pair):
        key = tuple(pair)
        if key not in self._channels:
            owner = 0
            for i, (prefix, allowed) in enumerate(self._channel_specs, 1):
                for side in (0, 1):
                    if pair[side].startswith(prefix) and pair[1 - side] in allowed:
                        if owner:
                            raise ValueError("Ambiguous contact owner")
                        owner = i if side else -i
            self._channels[key] = owner
        return self._channels[key]

    def observe_contacts(self, q, object_pose, contacts, frame_poses=None):
        frames = frame_poses or {}
        rotations = {id(object_pose): Rotation.from_quat(object_pose[3:]).as_matrix()}
        self.object_R = rotations[id(object_pose)]
        self.object_p = object_pose[:3]
        tools = []
        for j, (s, r, frame, sl) in enumerate(
            zip(self.case.data["arms"], self.robots, self.problem.frames, self.batch.slices)
        ):
            pose = frames.get(s.get("object_frame"), object_pose)
            if id(pose) not in rotations:
                rotations[id(pose)] = Rotation.from_quat(pose[3:]).as_matrix()
            self.object_rotations[j] = rotations[id(pose)]
            self.object_positions[j] = pose[:3]
            tools.append(r.fk(q[sl], frame))
        self._observed_tools = (q.copy(), np.asarray(tools))
        transforms = self._observed_tools[1]
        rows = []
        for c in contacts:
            channel = self._channel(c["pair"])
            if channel:
                rows.append((channel, *c["position"], *c["wrench"]))
        values = self.batch.filter(rows, transforms[:, :3, 3])
        self.previous_origins = self.batch.previous
        self.measured[:, :3] = (transforms[:, :3, :3].transpose(0, 2, 1) @ values[:, :3, None])[:, :, 0]
        self.measured[:, 3:] = values[:, 3:]

    def observation_terms(self, mj, model, data, frames, contacts):
        obj = self.problem.task_definition.object
        root = obj.tree.root
        if not (
            isinstance(obj, Robot)
            and obj.floating_base
            and obj.n == 0
            and len(frames) == 1
            and root in frames
            and self.scene.object_frames[root] == self.scene.object_roots["object"]
        ):
            return super().observation_terms(mj, model, data, frames, contacts)
        # Same pose and rotation used by the tool observer earlier in this tick.
        q = frames[root]
        dof = model.jnt_dofadr[model.body_jntadr[self._frames[root]]]
        v = np.empty(6)
        v[:3] = data.qvel[dof + 3 : dof + 6]
        v[3:] = self.object_R.T @ data.qvel[dof : dof + 3]
        maps, M, bias = obj.observer_terms(q, v, (root,) if contacts else ())
        return q, v, maps, M, bias

    worker = None

    def dispatch_allocation(self, q, v, ad, planned, active):
        if self.worker is None:
            return super().dispatch_allocation(q, v, ad, planned, active)
        return self.worker.request(self, q, v, ad, planned, active)

    def allocation_inputs(self, *args):
        return self._planned, self._holding

    def command(self, q, v, qd, vd, ad):
        observed, self._observed_tools = self._observed_tools, None
        if observed is None or not np.array_equal(observed[0], q):
            raise ValueError("Native point command requires a matching current observation")
        tools = observed[1][:, :3, :3]
        e = self.episode
        i, k, _ = e.phase(self.t)
        key = (i, k, self.t < e.preparation)
        if key != self._sample_key:
            self._planned, self._holding = super().allocation_inputs(q, v, qd, vd, ad)
            self._rotations = np.asarray(e.keyframes[i].rotations)
            self._normal = np.array(
                [
                    e.attached(j, self.t) and e.control_mode != "impedance_feedforward"
                    for j in range(len(self.servos))
                ],
                dtype=np.int32,
            )
            for servo, on in zip(self.servos, self._normal):
                servo.selection = self._selection[on]
            self._sample_key = key
        if self.worker is not None:
            # Any interval, tool activity or support change invalidates a delayed wrench.
            support = bool(np.linalg.norm(self.object_state[-1][3:6]) > 0.1)
            self.worker.poll(self, (i, self._holding, support))
        reactions = self.desired_reactions(q, v, qd, vd, ad)
        Rc = np.asarray(self.object_rotations) @ self._rotations
        desired = np.empty_like(self.measured)
        desired[:, :3] = (tools.transpose(0, 2, 1) @ (Rc @ reactions[:, :3, None]))[:, :, 0]
        desired[:, 3:] = (Rc @ reactions[:, 3:, None])[:, :, 0]
        tau = self.batch.step((q, v, qd, vd, ad), desired, self.measured, Rc, self._normal, self.dt)
        err = self.measured - desired
        Rt = Rc.transpose(0, 2, 1)
        err[:, :3] = ((Rt @ tools) @ err[:, :3, None])[:, :, 0]
        err[:, 3:] = (Rt @ err[:, 3:, None])[:, :, 0]
        entry = dict(
            time=self.t,
            force_error=err.tolist(),
            jaw_force=[[] for _ in self.servos],
            saturated=[s.last["saturated"] for s in self.servos],
        )
        if self.policy.separation_damping_Ns_m:
            entry.update(
                separation_N=self.extra_normal.tolist(), separating_speed_m_s=self.gap_rates.tolist()
            )
        self.logs.append(entry)
        return tau
