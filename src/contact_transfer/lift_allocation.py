"""Measured load redistribution for the docked RBY1 plus fixed position support."""

import numpy as np
from scipy.linalg import block_diag

from .online_wrench import WrenchAllocator
from .transfer_lift import GuardedLiftAdmittance, lift_contacts


def point_map(point, axes):
    """Map an angular-first local reaction into wrench at the object origin."""
    return np.block([[axes, np.cross(point, axes.T).T], [np.zeros((3, 3)), axes]])


class AllocatedLiftAdmittance(GuardedLiftAdmittance):
    """Retain the existing admittance and servo reserve around new force references."""

    def __init__(self, plan, scene, *, problem, kernel, **options):
        super().__init__(plan, scene, **options)
        if plan.drive is not None:
            raise ValueError("This controller covers the docked handover only")
        self.contacts = lift_contacts(problem, 1, problem.config["steps"][1])
        self.axes = [c.basis() for c in self.contacts]
        self.maps = [point_map(p, R) for p, R in zip(problem.points, self.axes, strict=True)]
        self.allocator = WrenchAllocator([c.capability for c in self.contacts], kernel=kernel)
        self.logs = []
        self.disturbance = np.zeros(6)
        self.last_v = None
        self.next_update = 0.0
        self.commanded = None
        self.held = None
        self.start = self.case.data["keyframes"][1]["time"]
        self.panel_id = int(scene.objects[0])
        self.dof = scene.model.jnt_dofadr[scene.model.body_jntadr[self.panel_id]]
        self.arm_rows = np.array(
            [
                i
                for i, name in enumerate(self.case.rby.joint_names)
                if name.startswith(("right_arm_", "left_arm_"))
            ]
        )
        self.effort = np.r_[self.case.rby.effort[self.arm_rows], self.case.panda.effort]

    def reaction_reference(self, t):
        return super().reaction_reference(t) if self.commanded is None else self.commanded

    def observe(self, mj, model, data, t):
        R = data.xmat[self.panel_id].reshape(3, 3)
        pos = data.xpos[self.panel_id]
        vel = data.qvel[self.dof : self.dof + 6]
        v = np.r_[vel[3:], R.T @ vel[:3]]
        q = np.r_[pos, data.xquat[self.panel_id][[1, 2, 3, 0]]]
        dt = model.opt.timestep
        if self.last_v is not None:
            net = np.zeros(6)
            for i in range(data.ncon):
                c = data.contact[i]
                if self.panel not in (c.geom1, c.geom2):
                    continue
                wrench = np.zeros(6)
                mj.mj_contactForce(model, data, i, wrench)
                basis = c.frame.reshape(3, 3).T * (1 if c.geom2 == self.panel else -1)
                force = basis @ wrench[:3]
                net[:3] += R.T @ (basis @ wrench[3:] + np.cross(c.pos - pos, force))
                net[3:] += R.T @ force
            panel = self.case.panel
            raw = panel.mass(q) @ ((v - self.last_v) / dt) + panel.bias(q, v) - net
            self.disturbance += dt / (dt + 0.03) * (raw - self.disturbance)
        self.last_v = v
        held = t < self.release
        if t >= self.start and (self.held != held or t + 1e-10 >= self.next_update):
            self.held = held
            self.next_update = t + 0.01
            self.allocate(t, R, data)
        super().observe(mj, model, data, t)

    def allocate(self, t, R, data):
        # Keep the planned net wrench in the measured contact basis. An unknown
        # additional external wrench needs the same signed reaction on the tools.
        rotations = [block_diag(R @ a, R @ a) for a in self.axes]
        original = super().reaction_reference(t)
        planned = np.stack([U.T @ w for U, w in zip(rotations, original, strict=True)])
        active = (True, True, self.held)
        if not self.held:
            planned[2] = 0.0
        rhs = np.hstack(self.maps) @ planned.ravel() + self.disturbance
        q = data.qpos[self.scene.qadr]
        v = data.qvel[self.scene.vadr]
        a = self.spline(t, 2)
        n = self.n
        base = data.xmat[self.base_body].reshape(3, 3)
        qf = np.r_[data.xpos[self.base_body], data.xquat[self.base_body][[1, 2, 3, 0]], q[:n]]
        vel = data.qvel[self.base_vadr : self.base_vadr + 6]
        vf = np.r_[vel[3:], base.T @ vel[:3], v[:n]]
        af = np.r_[np.zeros(3), -np.cross(vf[:3], vf[3:6]), a[:n]]
        mobile = self.case.floating
        support = self.case.panda
        rows = 6 + self.arm_rows
        bias = np.r_[
            mobile.inverse_dynamics(qf, vf, af)[rows], support.inverse_dynamics(q[n:], v[n:], a[n:])
        ]
        torque = [np.zeros((len(bias), 6)) for _ in active]
        for j, tool in enumerate(("tip_right", "tip_left")):
            J = mobile.jacobian(qf, tool, "world_aligned")[:, rows]
            torque[j][: len(rows)] = J.T @ rotations[j]
        torque[2][len(rows) :] = support.jacobian(q[n:], "tip", "world_aligned").T @ rotations[2]
        result = self.allocator.solve(self.maps, rhs, planned, torque, bias, self.effort, active)
        self.commanded = None
        if result["accepted"]:
            self.commanded = np.stack([U @ w for U, w in zip(rotations, result["reactions"], strict=True)])
        self.logs.append(
            dict(
                time=t,
                active=active,
                accepted=result["accepted"],
                status=result["status"],
                residual=result["residual"],
                rhs=rhs.tolist(),
                estimated_wrench=self.disturbance.tolist(),
                local=(result["reactions"] if result["accepted"] else planned).tolist(),
                wall_time_s=result["wall_time_s"],
            )
        )
