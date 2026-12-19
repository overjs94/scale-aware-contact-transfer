"""Record the exact motor inputs on an accepted-plan prefix, then remove object contact.

Replay explicitly records position setpoints as well as arm torques. Logged
actuator forces alone are insufficient to replay position servos.
"""

import argparse
import hashlib
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from contact_transfer.contact_simulation import MujocoContactScene
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_execution import FullContactController, FullEpisode
from contact_transfer.full_recording import write_json
from contact_transfer.full_scene import build_scene, check_passive_objects
from contact_transfer.perturbations import WrenchSchedule
from export_full_recording import load_recorded_plan


def replay(root, task, directory, seconds=0.2):
    directory.mkdir(parents=True, exist_ok=True)
    p, keys, rs, cs, _ = load_recorded_plan(root, task, model_directory=directory / "models")
    episode = FullEpisode(p, keys, rs, cs)
    original = ExecutionTrace.load(root / task / "full/native/execution.npz")
    m = original.metadata
    if m["attachments"] or m.get("external_disturbances") or not m["contacts_enabled"]:
        raise ValueError("Select a native unperturbed recording with contact and no attachments")
    if not 0 < seconds <= episode.duration:
        raise ValueError("Requested duration outside native horizon")
    names = m["joint_names"]
    commands = []
    output = dict(
        task=task,
        duration_s=seconds,
        dt_s=m["timestep"],
        measured_commands=True,
        identical_inputs=True,
        closed_loop_on=True,
        open_loop_off=True,
        scope="initial support only; no full-task success inferred",
    )
    for enabled, label in [(True, "on"), (False, "off")]:
        scene = build_scene(
            p, directory / (label + ".xml"), timestep=m["timestep"], contacts_enabled=enabled
        )
        model = mj.MjModel.from_xml_path(str(scene.path))
        drivers = {
            model.joint(int(j)).name: model.actuator(i).name
            for i, j in enumerate(model.actuator_trnid[:, 0])
        }
        if len(drivers) != model.nu or set(drivers).difference(names):
            raise ValueError("Cannot reconstruct joint actuator map")
        simulator = MujocoContactScene(
            scene.path,
            names,
            [drivers.get(n) for n in names],
            m["object_names"],
            actuator_modes=m["actuator_modes"],
            articulated_object_joints=(
                {scene.object_frames["moving"]: scene.object_joints["articulation"]}
                if task == "box"
                else {}
            ),
        )
        audit = check_passive_objects(
            simulator.model,
            scene.object_roots.values(),
            [s["id"] + "_" for s in p.specs if s.get("gripper_profile")],
        )
        if enabled:
            controller = FullContactController(episode, scene)

            def record(*args):
                u = controller.command(*args)
                commands.append(np.array(u, copy=True))
                return u

            policy = SimpleNamespace(command=record, observe=controller.observe)
        else:
            inputs = iter(commands)
            policy = SimpleNamespace(command=lambda *args: next(inputs).copy())
        trace = simulator.run(
            policy,
            controller.reference,
            seconds,
            initial_q=original.q[0],
            case_id=m["case_id"],
            plan_id=m["plan_id"],
            external_forces=WrenchSchedule(()),
        )
        if enabled:
            n = len(trace.time)
            delta = float(abs(trace.object_pose - original.object_pose[:n]).max())
            if delta > 1e-7 or not np.allclose(trace.q, original.q[:n], rtol=0, atol=1e-7):
                raise RuntimeError("Recorded prefix disagrees with native data")
            output["original_pose_max_difference"] = delta
        elif next(inputs, None) is not None:
            raise RuntimeError("Replay did not consume the full input sequence")
        times = {f.id: set() for f in p.task_definition.features}
        for t, pair, w in zip(trace.contact_time, trace.contact_pair, trace.contact_wrench):
            for spec in p.specs:
                gid = spec["group_id"]
                if (
                    any(g.startswith(spec["id"] + "_") for g in pair)
                    and any(g in scene.allowed_by_group[gid] for g in pair)
                    and np.linalg.norm(w[3:]) > 1e-3
                ):
                    times[gid].add(float(t))
        z = trace.object_pose[:, 0, 2]
        output[label] = dict(
            root=m["object_names"][0],
            drop_m=float(z[0] - z[-1]),
            loaded_steps={gid: len(ts) for gid, ts in times.items()},
            passive_body_audit=audit,
            scene_sha256=trace.metadata["scene_sha256"],
        )
    u = np.asarray(commands, dtype="<f8")
    output.update(command_shape=u.shape, command_sha256=hashlib.sha256(u.tobytes()).hexdigest())
    np.savez_compressed(
        directory / "inputs.npz", commands=u, joint_names=names, actuator_modes=m["actuator_modes"]
    )
    write_json(directory / "comparison.json", output)
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--task", choices=["panel", "box", "assembly"], required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=0.2)
    a = parser.parse_args()
    replay(a.root, a.task, a.output, a.seconds)
