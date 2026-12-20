"""Use the same Blender 4.5 Cycles studio for the whole replay catalog."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import bpy
import numpy as np
from render_cycles import palette, compose, position, studio, camera


def setup(group, pack, args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    if args.device != "CPU":
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = args.device
        prefs.refresh_devices()
        for device in prefs.devices:
            device.use = device.type == args.device
        if not any(d.use for d in prefs.devices):
            raise RuntimeError(f"No {args.device} Cycles device found")
        scene.cycles.device = "GPU"
    scene.render.use_persistent_data = True
    scene.cycles.samples = args.samples
    scene.cycles.seed = 41
    scene.cycles.max_bounces = 4
    scene.cycles.use_denoising = True
    scene.render.resolution_x = args.width
    scene.render.resolution_y = round(args.width*9/16)
    scene.render.resolution_percentage = 100
    scene.render.threads_mode = "FIXED"
    scene.render.threads = args.threads
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 93
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    mats = palette()
    bodies = compose(scene, pack, group, mats, two_tone=True)
    studio(scene, mats)
    return scene, bodies


def view_settings(name):
    # Camera framing only. No actor, fixture or physics state is moved.
    az, el = -43, 26
    if "box" in name or name == "clamshell":
        az, el = -56, 25
    if "assembly" in name:
        az, el = -32, 23
    if name.startswith(("mix-", "rby-", "mobile_")):
        az, el = -58, 21
    return SimpleNamespace(azimuth=az,elevation=el,zoom=1.,focus=None,lens=56.)


def render(file, out, args):
    group = json.loads(file.read_text())
    with np.load(file.with_suffix(".npz"), allow_pickle=False) as pack:
        scene, bodies = setup(group, pack, args)
    for entry in group["records"]:
        info = entry["info"]
        name = info["recording_id"]
        if args.ids and name not in args.ids:
            continue
        for obj, frames in zip(group["visuals"], entry["worlds"], strict=True):
            obj["world"] = frames
        indices = info["indices"]
        cam = camera(scene, bodies, range(len(indices)), view_settings(name))
        bpy.context.view_layer.update()
        record = dict(info, engine="Blender Cycles", version=bpy.app.version_string,
                      resolution=[scene.render.resolution_x,scene.render.resolution_y],
                      samples=args.samples, device=args.device, lens_mm=cam.data.lens,
                      camera_world=[list(row) for row in cam.matrix_world], frames=[])
        for i, index in enumerate(indices):
            path = out / (name + "-" + str(index) + ".jpg")
            position(bodies, i)
            scene.render.filepath = str(path.resolve())
            bpy.ops.render.render(write_still=True)
            record["frames"].append(dict(index=index,time_s=info["times"][i],file=path.name,
                                         sha256=sha256(path.read_bytes()).hexdigest()))
        (out/(name+".json")).write_text(json.dumps(record,separators=(",",":"),allow_nan=False)+"\n")
        bpy.data.objects.remove(cam, do_unlink=True)
        print("Rendered", name, len(indices), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("packed",type=Path)
    cli.add_argument("output",type=Path)
    cli.add_argument("--threads",type=int,default=4)
    cli.add_argument("--device",default="CPU",choices=("CPU","CUDA","OPTIX","HIP","METAL","ONEAPI"))
    cli.add_argument("--samples",type=int,default=3)
    cli.add_argument("--width",type=int,default=720)
    cli.add_argument("--ids",nargs="+")
    args = cli.parse_args()
    if args.samples < 1 or args.threads < 1 or args.width < 64:
        cli.error("Positive threads and samples, width >= 64 required")
    args.output.mkdir(parents=True,exist_ok=True)
    for f in sorted(args.packed.glob("*.json"),key=lambda p:-p.stat().st_size):
        if args.ids and not any(x["info"]["recording_id"] in args.ids
                                for x in json.loads(f.read_text())["records"]):
            continue
        render(f,args.output,args)
