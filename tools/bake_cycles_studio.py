"""Export linear studio illumination and base colors from the Cycles worker."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import bpy
from mathutils import Vector

from render_cycles import palette, studio


def output(scene, file, width, height, samples, fmt):
    scene.render.image_settings.file_format = fmt
    scene.render.resolution_x, scene.render.resolution_y = width, height
    scene.render.resolution_percentage = 100
    scene.render.filepath = str(file.resolve())
    scene.cycles.samples = samples
    scene.cycles.seed = 41
    bpy.ops.render.render(write_still=True)
    return dict(file=file.name, width=width, height=height, samples=samples,
                sha256=sha256(file.read_bytes()).hexdigest())


def environment(scene, root):
    mats = palette()
    studio(scene, mats)
    # Cycles area emitters illuminate the work surface but do not appear
    # directly on camera rays. Record the emitter faces in the probe only.
    for lamp in list(scene.objects):
        if lamp.type != "LIGHT":
            continue
        bpy.ops.mesh.primitive_plane_add(size=1, location=lamp.location)
        card = bpy.context.object
        card.rotation_euler = lamp.rotation_euler
        card.scale = (lamp.data.size, lamp.data.size_y, 1)
        for attr in ("diffuse", "glossy", "shadow", "transmission", "volume_scatter"):
            setattr(card, "visible_"+attr, False)
        mat = bpy.data.materials.new(lamp.name+" face")
        mat.use_nodes = True
        emission = mat.node_tree.nodes.new("ShaderNodeEmission")
        emission.inputs["Color"].default_value = (*lamp.data.color,1)
        emission.inputs["Strength"].default_value = lamp.data.energy/(3.14159*card.scale.x*card.scale.y)
        mat.node_tree.links.new(emission.outputs[0],mat.node_tree.nodes["Material Output"].inputs[0])
        card.data.materials.append(mat)
    bpy.ops.object.camera_add(location=(0,0,.65))
    cam = scene.camera = bpy.context.object
    cam.data.type = 'PANO'
    cam.data.panorama_type = 'EQUIRECTANGULAR'
    cam.rotation_euler = Vector((0,1,0)).to_track_quat("-Z","Y").to_euler()
    scene.cycles.max_bounces = 3
    return output(scene, root/"studio.hdr", 768, 384, 3, "HDR")


def maps(scene, root):
    mats = palette()
    studio(scene, mats)
    plane = bpy.data.objects["Studio surface (display only)"]
    bpy.ops.object.camera_add(location=(0,0,1))
    cam = scene.camera = bpy.context.object
    cam.data.type = "ORTHO"
    scene.view_settings.view_transform = "Standard"
    scene.cycles.use_denoising = False
    result = {}
    for name, span in (("oak",.65), ("stained",.65), ("plate",1.)):
        mat = mats[name]
        tree = mat.node_tree
        color = tree.nodes["Principled BSDF"].inputs["Base Color"].links[0].from_socket
        emission = tree.nodes.new("ShaderNodeEmission")
        tree.links.new(color,emission.inputs["Color"])
        tree.links.new(emission.outputs[0],tree.nodes["Material Output"].inputs[0])
        plane.data.materials[0] = mat
        cam.data.ortho_scale = span
        result[name] = output(scene,root/(name+".png"),768,768,3,"PNG")
    return result


def fresh(threads):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.threads_mode = "FIXED"
    scene.render.threads = threads
    return scene


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--threads",type=int,default=4)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    record = dict(version=bpy.app.version_string, engine="Blender Cycles",
                  environment=environment(fresh(args.threads),args.output),
                  maps=maps(fresh(args.threads),args.output))
    (args.output/"studio.json").write_text(json.dumps(record,indent=2)+"\n")
