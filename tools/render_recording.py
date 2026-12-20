"""Render an integrated execution, instrument log or replay JSON in a separate Cycles process."""
import argparse
from pathlib import Path
import json
import math
import os
import re
import shutil
import subprocess
import tempfile

import numpy as np
from contact_transfer.execution import ExecutionTrace
from export_sequence_viewer import layout, trace_states
from prepare_cycles_library import fetch, normalize
from prepare_replay_render import digest, pack

ROOT = Path(__file__).resolve().parents[1]


def recorded_arms(src, meta, case):
    if 'arm_models' in meta:
        return meta['arm_models']
    # Traces predating embedded model identity can have a sibling full plan.
    folder = src.parent.parent
    if (folder/'planning').is_dir() and (folder/'result.json').exists():
        selection = json.loads((folder/'result.json').read_text())['selection']
        candidate = ''.join(selection['selected_types'])+'_'+''.join(map(str,selection['selected_assignment']))
        manifest = folder/'planning'/candidate/'planning-manifest.json'
        if digest(src.parent/'scene.xml') != meta['scene_sha256']:
            raise ValueError("Native scene does not match the trace")
        return json.loads(manifest.read_text())['models'][:3]
    # A copied trace from the first short-tool run can be identified even
    # when the caller did not copy its companion planning directory.
    archive = ROOT/'docs/validation/short-tip/plans'/case/'full'
    if (archive/'trace-summary.json').exists():
        saved = json.loads((archive/'trace-summary.json').read_text())
        if all(meta[k] == saved[k] for k in ('case_id','plan_id','scene_sha256')):
            selected = json.loads((archive/'result.json').read_text())['selection']
            name = ''.join(selected['selected_types'])+'_'+''.join(map(str,selected['selected_assignment']))
            return json.loads((archive/'planning'/name/'planning-manifest.json').read_text())['models'][:3]
    return None


def match_arm_models(specs, models, root):
    """Select the physical URDF, including the tool, before indexing measured joints."""
    from scipy.spatial.transform import Rotation
    short = './models/panda_point_65/model.json'
    offset = 0
    if len(models) != 3:
        raise ValueError("Expected three recorded arms")
    for i, spec in enumerate(specs):
        size = len(spec['q_indices'])
        if i < len(models):
            model = models[i]
            current = json.loads((root/spec['manifest']).read_text())
            if model['urdf_sha256'] != current['urdf_sha256']:
                if model['urdf_sha256'] != json.loads((root/short).read_text())['urdf_sha256']:
                    raise ValueError("Unknown recorded tool. Export the full recording with its URDFs.")
                spec.update(manifest=short, model='panda_point_65', joint_names=specs[1]['joint_names'][:7],
                            dof=7, locked_joints={})
                size = 7
            transform = np.asarray(model['base_pose'])
            spec['base_pose'] = dict(position=transform[:3,3].tolist(),
                quaternion_xyzw=Rotation.from_matrix(transform[:3,:3]).as_quat().tolist())
        spec['q_indices'] = list(range(offset, offset+size))
        offset += size


def measured_support_models(src, specs, meta):
    """Bind the rendered links and measured joint layout to both prepared URDFs."""
    from contact_transfer.robot import Robot
    from contact_transfer.spherical_tool import specification

    paths = [src.parent / name for name in ('mobile-support.urdf','external-support.urdf')]
    if 'support_tools' not in meta and not any(p.exists() for p in paths):
        return {}
    if digest(src.parent/'scene.xml') != meta['scene_sha256']:
        raise ValueError('Changed mobile scene')
    profiles = meta.get('support_tools')
    if profiles is None:
        # Earlier native runs carry the hashes in adjacent planning records.
        case = src.parent/'case.json'
        if case.exists():
            saved = json.loads(case.read_text())
            profiles = [saved[k] for k in ('mobile_support_tool','external_support_tool')]
        else:
            profiles = json.loads((src.parent.parent/'planning.json').read_text())['support_tools']
    models = {}
    offset = 0
    for spec, path, profile in zip(specs[:2], paths, profiles, strict=True):
        if (profile['urdf_sha256'] != specification()['urdf_sha256']
                or digest(path) != profile['prepared_urdf_sha256']):
            raise ValueError('Unrecognized or modified support tool model')
        robot = Robot(path)
        size = robot.n + (7 if spec['floating_base'] else 0)
        spec.update(joint_names=list(robot.joint_names), dof=robot.n,
                    q_indices=list(range(offset,offset+size)), locked_joints={})
        offset += size
        models[spec['id']] = (path, profile['prepared_urdf_sha256'])
    specs[2]['q_indices'] = list(range(offset,offset+7))
    return models


def native_clip(src, case, web_root=ROOT/'web'):
    trace = ExecutionTrace.load(src)
    meta = trace.metadata
    specs, env, _ = layout(case)
    prepared = measured_support_models(src, specs, meta) if case in ('mix','rby') else {}
    if case in ('box', 'panel', 'assembly'):
        models = recorded_arms(src, meta, case)
        if models is not None:
            match_arm_models(specs, models, web_root)
    idx = np.arange(len(trace.time))
    states = trace_states(case, specs, meta, trace.q, trace.object_pose, idx)
    return dict(id=case + "-trace", instances=specs, environment=env, _prepared=prepared,
                q=states, times=trace.time, _coordinates_only=True,
                provenance=dict(plan_id=meta["plan_id"], engine=meta["engine"],
                                case_id=meta["case_id"], engine_version=meta["engine_version"]))


def experiment_clip(data):
    """An explicit, synchronized measurement layout, without planned poses or attachment rules."""
    if data.get("format") != "measured-xyz-xyzw-v1" or not data.get("instances"):
        raise ValueError("Expected measured-xyz-xyzw-v1 with model instances")
    q = np.asarray(data["q"], dtype=float)
    if q.ndim != 2 or not np.isfinite(q).all() or len(q) != len(data["times"]):
        raise ValueError("Invalid measured state matrix")
    used, names = [], set()
    for spec in data["instances"]:
        if not spec["id"] or spec["id"] in names:
            raise ValueError("Repeated or missing instance name")
        names.add(spec["id"])
        idx = spec["q_indices"]
        if not all(type(i) is int and 0 <= i < q.shape[1] for i in idx):
            raise ValueError("Invalid column index")
        used.extend(idx)
        if spec["floating_base"]:
            if len(idx) < 7 or not np.allclose(np.linalg.norm(q[:, idx[3:7]], axis=1), 1, atol=1e-6):
                raise ValueError("Floating body needs unit xyzw orientations")
    if sorted(used) != list(range(q.shape[1])):
        raise ValueError("Every measurement column must be assigned exactly once")
    return dict(id="experiment-" + data["id"], instances=data["instances"],
                environment=data.get("environment", []), times=data["times"], q=q,
                _coordinates_only=True)


def schedule(times, fps, at):
    t = np.asarray(times, dtype=float)
    if t.ndim != 1 or not t.size or not np.isfinite(t).all() or (np.diff(t) <= 0).any():
        raise ValueError("Times must be finite and strictly increasing")
    if at is not None:
        if not t[0] <= at <= t[-1]:
            raise ValueError("Still outside measured interval")
        grid = np.array([at])
    else:
        if not 0 < fps <= 120:
            raise ValueError("Expected 0 < fps <= 120")
        # Hold the last sample for at most one extra frame on the fixed-rate clock.
        count = math.ceil((t[-1] - t[0]) * fps - 1e-9)
        grid = np.minimum(t[0] + np.arange(count + 1) / fps, t[-1])
        grid[-1] = t[-1]
    right = np.clip(np.searchsorted(t, grid), 0, len(t) - 1)
    left = np.maximum(right - 1, 0)
    return np.where(np.abs(t[left] - grid) <= np.abs(t[right] - grid), left, right)


def encode(out, record, indices, fps):
    by_index = {x["index"]: x for x in record["frames"]}
    if set(indices) != set(by_index):
        raise ValueError("Rendered and measured frame sets differ")
    for f in by_index.values():
        if digest(out / f["file"]) != f["sha256"]:
            raise ValueError("Frame hash mismatch")
    movie = out / "replay.mp4"
    args = ["ffmpeg", "-v", "error", "-nostdin", "-f", "image2pipe", "-framerate", str(fps),
            "-vcodec", "mjpeg", "-i", "pipe:0", "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2",
            "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(movie)]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
        for idx in indices:
            proc.stdin.write((out / by_index[idx]["file"]).read_bytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("FFmpeg encoding failed")
    return dict(file=movie.name, sha256=digest(movie), fps=fps, sample_indices=indices.tolist())


def render(a):
    if a.at is None and not shutil.which("ffmpeg"):
        raise RuntimeError("Install FFmpeg with libx264 or request a still with --at SECONDS")
    if a.trace:
        if not a.task:
            raise ValueError("--trace requires --task")
        data, src, kind = native_clip(a.trace, a.task, a.web_root), a.trace, "execution"
    elif a.experiment:
        data, src, kind = experiment_clip(json.loads(a.experiment.read_text())), a.experiment, "experiment"
    else:
        data, src, kind = json.loads(a.recording.read_text()), a.recording, "replay"
        normalize(data)
    name = data["id"]
    if not re.fullmatch("[A-Za-z0-9_-]+", name):
        raise ValueError("Unsafe recording ID")
    indices = schedule(data["times"], a.fps, a.at)
    if a.fetch:
        fetch()
    if a.output.exists():
        raise FileExistsError("Select a new output directory to preserve previous renders")
    stage, arrays = pack(src, None, web_root=a.web_root, library=True, data=data,
                         prepared=data['_prepared'] if a.trace else None,
                         times=np.asarray(data["times"])[np.unique(indices)])
    info = stage["info"]
    info.update(input_kind=kind, provenance=data.get("provenance", {}))
    group = dict(meshes=stage["meshes"], visuals=stage["visuals"],
                 records=[dict(info=info, worlds=[v.pop("world") for v in stage["visuals"]])])
    a.output.mkdir(parents=True)
    with tempfile.TemporaryDirectory(dir=a.output) as tmp:
        np.savez(Path(tmp)/"job.npz", **arrays)
        (Path(tmp)/"job.json").write_text(json.dumps(group, allow_nan=False))
        cmd = [a.cycles_python, str(ROOT/"tools/render_cycles_library.py"), tmp, str(a.output),
               "--device", a.device, "--threads", str(a.threads), "--samples", str(a.samples),
               "--width", str(a.width)]
        subprocess.run(cmd, check=True)
    manifest = a.output/(name + ".json")
    record = json.loads(manifest.read_text())
    if record["recording_sha256"] != digest(src):
        raise RuntimeError("Input changed while rendering")
    if a.at is None:
        record["movie"] = encode(a.output, record, indices, a.fps)
        manifest.write_text(json.dumps(record, allow_nan=False, indent=2) + "\n")
    print("Verified Cycles output", manifest)


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--trace", type=Path, help="Native execution.npz")
    src.add_argument("--recording", type=Path, help="Exported web JSON")
    src.add_argument("--experiment", type=Path, help="Synchronized measured-xyz-xyzw-v1 log")
    p.add_argument("--task", choices=["panel", "assembly", "box", "mix", "rby"])
    p.add_argument("--web-root", type=Path, default=ROOT/"web")
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--fetch", action="store_true", help="Populate the pinned repository visual cache")
    p.add_argument("--cycles-python", default=os.environ.get("CYCLES_PYTHON", "python"))
    p.add_argument("--device", default="CPU", choices=["CPU","CUDA","OPTIX","HIP","METAL","ONEAPI"])
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--samples", type=int, default=32)
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--fps", type=float, default=24.)
    p.add_argument("--at", type=float, help="Render just one still at the nearest recorded time (s)")
    return p.parse_args(argv)


if __name__ == "__main__":
    render(parse())
