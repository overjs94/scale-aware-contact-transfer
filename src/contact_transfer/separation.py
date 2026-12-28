"""Bounded separating-speed feedback for loaded point contacts on supported objects."""

import numpy as np


def point_correction(references, speeds, capabilities, damping):
    """Normal-only addition. A lost contact has no velocity measurement and gets no boost."""
    correction = np.zeros(len(capabilities))
    if not np.isfinite(speeds).all() or not np.isfinite(damping) or damping < 0:
        raise ValueError("Expected finite gap rates and nonnegative damping")
    for i, (w, speed, cap) in enumerate(zip(references, speeds, capabilities, strict=True)):
        if cap.kind == "P" and w[5] > 0.1 and speed > 0:
            correction[i] = min(damping * speed, 0.1 * cap.normal_max, max(0.0, cap.normal_max - w[5]))
    return correction


def separating_speeds(c, mj, model, data):
    """Read the normal row of each active elliptic contact, independent of geom ordering."""
    if model.opt.cone != mj.mjtCone.mjCONE_ELLIPTIC:
        raise ValueError("Normal velocity feedback requires elliptic contact coordinates")
    obj = c.problem.task_definition.object
    environment = c.object_state[-1]
    speeds = np.zeros(len(c.problem.specs))
    owners = {}
    for j, (f, spec, cap) in enumerate(
        zip(
            c.problem.task_definition.features,
            c.problem.specs,
            c.problem.hardware_capabilities,
            strict=True,
        )
    ):
        if cap.kind != "P":
            continue
        start = obj.v_slices[f.frame].start if hasattr(obj, "v_slices") else 0
        if np.linalg.norm(environment[start + 3 : start + 6]) > 0.1:
            owners[j] = (spec["id"] + "_tool_collision_", c.scene.allowed_by_group[f.id])
    if not owners:
        return speeds
    for k in range(data.ncon):
        contact = data.contact[k]
        row = contact.efc_address
        if row < 0:
            continue
        a, b = (c._geom_names[g] for g in contact.geom)
        for j, (prefix, allowed) in owners.items():
            if (a.startswith(prefix) and b in allowed) or (b.startswith(prefix) and a in allowed):
                speeds[j] = max(speeds[j], float(data.efc_vel[row]))
    return speeds
