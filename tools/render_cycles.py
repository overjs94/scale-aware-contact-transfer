"""Blender 4.5 LTS worker. Only the offline display scene is modified."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector
import numpy as np


def material(name, color, roughness, metal=0.0, coat=0.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = (*color, 1)
    shader.inputs["Metallic"].default_value = metal
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Coat Weight"].default_value = coat
    shader.inputs["Coat Roughness"].default_value = 0.24
    return mat


def textured(name, scale, colors, depth, roughness, metal=0.0):
    mat = material(name, colors[0], roughness, metal, 0.13)
    nodes, link = mat.node_tree.nodes, mat.node_tree.links.new
    shader = nodes.get("Principled BSDF")
    coord = nodes.new("ShaderNodeTexCoord")
    stretch = nodes.new("ShaderNodeVectorMath")
    stretch.operation = "MULTIPLY"
    stretch.inputs[1].default_value = scale
    link(coord.outputs["Object"], stretch.inputs[0])
    noise = nodes.new("ShaderNodeTexNoise")
    link(stretch.outputs[0], noise.inputs[0])
    for key, val in [("Scale", 1.0), ("Detail", 5.0), ("Roughness", 0.65), ("Distortion", 0.25)]:
        noise.inputs[key].default_value = val
    ramp = nodes.new("ShaderNodeValToRGB")
    a, b = ramp.color_ramp.elements
    a.position, b.position = 0.24, 0.76
    a.color, b.color = (*colors[0], 1), (*colors[-1], 1)
    for x, c in zip(np.linspace(0.24, 0.76, len(colors))[1:-1], colors[1:-1]):
        ramp.color_ramp.elements.new(x).color = (*c, 1)
    link(noise.outputs["Fac"], ramp.inputs[0])
    link(ramp.outputs[0], shader.inputs["Base Color"])
    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.27
    bump.inputs["Distance"].default_value = depth
    link(noise.outputs["Fac"], bump.inputs["Height"])
    link(bump.outputs["Normal"], shader.inputs["Normal"])
    return mat


def palette():
    grain = [
        (0.195, 0.066, 0.019),
        (0.33, 0.135, 0.044),
        (0.49, 0.235, 0.084),
        (0.385, 0.164, 0.059),
        (0.6, 0.324, 0.132),
    ]
    return dict(
        ceramic=material("Pearl powder coat", (0.78, 0.804, 0.819), 0.27, 0.09, 0.25),
        graphite=material("Graphite", (0.025, 0.033, 0.045), 0.34, 0.52, 0.18),
        black=material("Hard anodized", (0.012, 0.018, 0.024), 0.32, 0.52),
        pad=material("Elastomer", (0.014, 0.017, 0.021), 0.72),
        steel=material("Brushed steel", (0.36, 0.4, 0.45), 0.29, 0.84),
        fixture=material("Blue steel", (0.091, 0.139, 0.171), 0.34, 0.59),
        tool=material("Coated sphere", (0.014, 0.173, 0.187), 0.43, 0.06),
        oak=textured("Oiled oak", (5.0, 150.0, 225.0), grain, 0.00032, 0.4),
        stained=textured("Smoked oak", (6.0, 145.0, 220.0),
                         [(r*.36, g*.39, b*.48) for r,g,b in grain], 0.00027, 0.37),
        oak_vertical=textured("Oak upright", (160.0, 160.0, 7.0), grain, 0.00032, 0.4),
        plate=textured(
            "Tooling plate",
            (6.0, 92.0, 8.0),
            [(0.135, 0.16, 0.18), (0.285, 0.315, 0.34)],
            0.00007,
            0.47,
            0.55,
        ),
    )


def link_material(item, rgb=None):
    label = item["material"].lower()
    if item["role"] == "fixture":
        return "fixture"
    if "metal" in label:
        return "steel"
    if item["role"] in ("free_furniture", "free_articulated_object"):
        return "oak_vertical" if item["link"] == "leg" else "oak"
    if "silicone" in item["link"]:
        return "pad"
    if rgb is not None:
        return "ceramic" if sum(rgb) > 1.5 else "graphite"
    return {"black": "black", "body_gray": "graphite", "gray": "steel", "tool": "tool"}.get(
        label, "graphite"
    )


def primitive(item):
    kind = item["kind"]
    if kind == "box":
        bpy.ops.mesh.primitive_cube_add(size=1.0)
        obj = bpy.context.object
        obj.data.transform(Matrix.Diagonal((*item["size"], 1.0)))
        mod = obj.modifiers.new("Edge finish", "BEVEL")
        mod.width = min(0.0013, min(item["size"]) * 0.04)
        mod.segments = 4
        mod.harden_normals = True
        obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
    elif kind == "sphere":
        bpy.ops.mesh.primitive_uv_sphere_add(segments=64, ring_count=32, radius=item["radius"])
        obj = bpy.context.object
        for p in obj.data.polygons:
            p.use_smooth = True
    elif kind == "cylinder":
        bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=item["radius"], depth=item["length"])
        obj = bpy.context.object
        for p in obj.data.polygons:
            p.use_smooth = len(p.vertices) == 4
    else:
        raise ValueError(kind)
    return obj


def make_surface(key, pack, mesh_cache):
    if key not in mesh_cache:
        m = bpy.data.meshes.new(key)
        m.from_pydata(pack[key + "_v"].tolist(), [], pack[key + "_f"].tolist())
        m.update()
        if key + "_n" in pack:
            m.polygons.foreach_set("use_smooth", np.ones(len(m.polygons), dtype=bool))
            m.normals_split_custom_set(pack[key + "_n"].tolist())
        mesh_cache[key] = m
    obj = bpy.data.objects.new(key, mesh_cache[key])
    bpy.context.collection.objects.link(obj)
    return obj


def compose(scene, pack, stage, mats, *, two_tone=False):
    bodies, cache = [], {}
    for item in stage["visuals"]:
        for key in item.get("meshes", [None]):
            if key:
                obj = make_surface(key, pack, cache)
                rgb = stage["meshes"][key]["color"]
            else:
                obj = primitive(item)
                rgb = None
            obj.name = item["id"] + "." + item["link"]
            if not obj.data.materials:
                obj.data.materials.append(None)
            obj.material_slots[0].link = "OBJECT"
            finish = link_material(item, rgb)
            if (two_tone and item["role"] == "free_articulated_object"
                    and item["link"] == "base" and finish == "oak"):
                finish = "stained"
            obj.material_slots[0].material = mats[finish]
            bodies.append((item, obj))
    return bodies


def position(bodies, i):
    for item, obj in bodies:
        obj.matrix_world = Matrix(item["world"][i]) @ Matrix.Diagonal(
            (*item.get("scale", [1.0, 1.0, 1.0]), 1.0)
        )
    bpy.context.view_layer.update()


def area(name, pos, target, watts, size, height, color):
    light = bpy.data.lights.new(name, "AREA")
    light.shape = "RECTANGLE"
    light.energy = watts
    light.size, light.size_y = size, height
    light.color = color
    obj = bpy.data.objects.new(name, light)
    bpy.context.collection.objects.link(obj)
    obj.location = pos
    obj.rotation_euler = (Vector(target) - Vector(pos)).to_track_quat("-Z", "Y").to_euler()


def studio(scene, mats):
    scene.world = bpy.data.worlds.new("Cool ambient")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes.get("Background").inputs[0].default_value = (0.36, 0.45, 0.58, 1.0)
    scene.world.node_tree.nodes.get("Background").inputs[1].default_value = 0.42
    area("Softbox", (-1.5, -1.6, 3.5), (0, 0, 0.3), 200, 2.4, 1.6, (1.0, 0.91, 0.8))
    area("Strip light", (2.1, 0.8, 2.8), (0, 0, 0.4), 210, 0.7, 2.6, (0.8, 0.9, 1.0))
    area("Rim", (-1.0, 2.5, 2.7), (0, 0, 0.55), 280, 1.8, 1.1, (0.82, 0.91, 1.0))
    bpy.ops.mesh.primitive_plane_add(size=50, location=(0, 0, -0.001))
    plate = bpy.context.object
    plate.name = "Studio surface (display only)"
    plate.data.materials.append(mats["plate"])
    # Machined hole pattern in the work surface shader. No extra object
    # supports or physical fixtures are generated in the renderer.
    mat = mats["plate"]
    nodes, link = mat.node_tree.nodes, mat.node_tree.links.new
    shader = nodes.get("Principled BSDF")
    vor = nodes.new("ShaderNodeTexVoronoi")
    vor.voronoi_dimensions = "2D"
    vor.inputs["Scale"].default_value = 10.0
    vor.inputs["Randomness"].default_value = 0.0
    link(nodes.get("Texture Coordinate").outputs["Object"], vor.inputs["Vector"])
    ramp = nodes.new("ShaderNodeValToRGB")
    a, b = ramp.color_ramp.elements
    a.position, b.position = 0.024, 0.037
    a.color = (0.065, 0.078, 0.09, 1.0)
    b.color = (1.0, 1.0, 1.0, 1.0)
    ramp.color_ramp.elements.new(0.032).color = (1.6, 1.6, 1.6, 1.0)
    link(vor.outputs["Distance"], ramp.inputs[0])
    tint = nodes.new("ShaderNodeMixRGB")
    tint.blend_type = "MULTIPLY"
    tint.inputs[0].default_value = 1.0
    link(shader.inputs["Base Color"].links[0].from_socket, tint.inputs[1])
    link(ramp.outputs[0], tint.inputs[2])
    link(tint.outputs[0], shader.inputs["Base Color"])


def camera(scene, bodies, frames, args):
    bpy.ops.object.camera_add()
    cam = scene.camera = bpy.context.object
    az, el = np.deg2rad([args.azimuth, args.elevation])
    direction = Vector((np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)))
    rot = (-direction).to_track_quat("-Z", "Y")
    cam.rotation_euler = rot.to_euler()
    cam.data.lens = args.lens
    view = np.asarray(rot.to_matrix())
    bounds = []
    for i in frames:
        position(bodies, i)
        for _, obj in bodies:
            corners = np.array([obj.matrix_world @ Vector(c) for c in obj.bound_box])
            bounds.append(corners @ view)
    points = np.concatenate(bounds)
    center = (points.max(0) + points.min(0)) / 2
    xy = abs(points[:, :2] - center[:2])
    depth = points[:, 2] - center[2]
    extent = np.maximum(xy[:, 0], xy[:, 1] * scene.render.resolution_x / scene.render.resolution_y)
    distance = np.max(depth + extent * 2 * args.lens / 36 * 1.065)
    if args.focus:
        center = np.array(args.focus) @ view
    cam.location = Vector(view @ center) + direction * float(distance / args.zoom)
    cam.data.dof.use_dof = True
    cam.data.dof.focus_distance = float(distance / args.zoom)
    cam.data.dof.aperture_fstop = 7.1
    return cam


def run(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = args.samples
    scene.cycles.seed = 41
    scene.cycles.max_bounces = 5
    scene.cycles.use_denoising = True
    scene.render.resolution_x = args.width
    scene.render.resolution_y = round(args.width * 9 / 16)
    scene.render.resolution_percentage = 100
    scene.render.threads_mode = "FIXED"
    scene.render.threads = args.threads
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 95
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    pack = np.load(args.scene, allow_pickle=False)
    stage = json.loads(str(pack["scene"]))
    info = stage["info"]
    frames = args.frames or list(range(len(info["times"])))
    if any(i < 0 or i >= len(info["times"]) for i in frames):
        raise ValueError("Unknown frame in packed scene")
    mats = palette()
    bodies = compose(scene, pack, stage, mats, two_tone=args.two_tone)
    studio(scene, mats)
    cam = camera(scene, bodies, frames, args)
    args.output.mkdir(parents=True, exist_ok=True)
    for i in frames:
        position(bodies, i)
        name = info["recording_id"] + "-" + str(info["indices"][i])
        path = args.output / (name + ".jpg")
        scene.render.filepath = str(path.resolve())
        bpy.ops.render.render(write_still=True)
        report = dict(
            **info,
            sample_index=info["indices"][i],
            time_s=info["times"][i],
            engine="Blender Cycles",
            version=bpy.app.version_string,
            resolution=[scene.render.resolution_x, scene.render.resolution_y],
            samples=args.samples,
            two_tone=args.two_tone,
            camera_world=[list(row) for row in cam.matrix_world],
            lens_mm=cam.data.lens,
            seed=scene.cycles.seed,
            sha256=sha256(path.read_bytes()).hexdigest(),
        )
        path.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--frames", type=int, nargs="+")
    parser.add_argument("--azimuth", type=float, default=-42.0)
    parser.add_argument("--elevation", type=float, default=30.0)
    parser.add_argument("--zoom", type=float, default=1.0)
    parser.add_argument("--focus", type=float, nargs=3)
    parser.add_argument("--lens", type=float, default=56.0)
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument("--two-tone", action="store_true", help="Use a darker oak finish on the box base")
    parser.add_argument("--threads", type=int, default=4)
    run(parser.parse_args(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else None))
