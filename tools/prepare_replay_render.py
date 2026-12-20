"""Pack measured poses, visual geometry and provenance for an offline renderer."""

import argparse
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from contact_transfer.assets import asset_manifest, fetch_native_assets
from contact_transfer.robot import Robot
from contact_transfer.urdf import origin


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def checked_path(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError(f"Asset outside recording bundle: {relative}")
    return path


def pose(value):
    T = np.eye(4)
    T[:3, 3] = value["position"]
    q = np.array(value.get("quaternion_xyzw", [0, 0, 0, 1]), float)
    if not np.isclose(q @ q, 1.0, atol=1e-6):
        raise ValueError("Invalid base quaternion")
    T[:3, :3] = Rotation.from_quat(q).as_matrix()
    return T


def spherical_tools(root):
    """Read fixed sphere mount geometry, including the optional extension link."""
    joints = {j.find("child").get("link"): j for j in root.findall("joint[@type='fixed']")}
    result = []
    for link in root.findall("link"):
        sphere = link.find("collision/geometry/sphere")
        if sphere is None:
            continue
        name = link.get("name")
        for tip, edge in joints.items():
            if not tip.startswith("tip") or edge.find("parent").get("link") != name or name not in joints:
                continue
            mount = joints[name]
            R, p = origin(mount)
            parent = mount.find("parent").get("link")
            if parent == "extension" and parent in joints:
                ext = joints[parent]
                A, b = origin(ext)
                R, p = A @ R, A @ p + b
                parent = ext.find("parent").get("link")
            _, v = origin(edge)
            _, c = origin(link.find("collision"))
            result.append(dict(mount=parent, tip=tip, radius_m=float(sphere.get("radius")),
                               center_m=float(np.linalg.norm(p + R @ c)),
                               tcp_m=float(np.linalg.norm(p + R @ v))))
    return result


def measured_fk(robot, spec, data, index):
    sample = np.asarray(data["q"][index])[spec["q_indices"]]
    root = 7 if spec["floating_base"] else 0
    names = spec["joint_names"]
    if (
        len(names) != len(set(names))
        or set(names) != set(robot.joint_names)
        or sample.size != root + len(names)
        or not np.isfinite(sample).all()
    ):
        raise ValueError("Recording and URDF joint layout disagree")
    values = dict(zip(names, sample[root:]))
    q = np.r_[sample[:root], [values[n] for n in robot.joint_names]]
    fk = {link: robot.fk(q, link) for link in robot.tree.links}
    if data.get("native_sequence") or data.get("_coordinates_only"):
        # Compact clips contain the measured coordinates only. Do not report
        # independent link-origin errors against a second copy of our own FK.
        return fk, None
    positions = dict(zip(data["link_names"], data["positions"][index], strict=True))
    errors = []
    for link, T in fk.items():
        key = (spec["id"] + "_" if spec["id"] else "") + link
        errors.append(np.linalg.norm(T[:3, 3] - positions[key]))
    error = float(max(errors))
    if not np.isfinite(error) or error > 1e-5:
        raise ValueError(f"Recorded and reconstructed link origins disagree by {error} m")
    return fk, error


def visual_catalog(cache, *, library=False):
    entries = asset_manifest()["components"]
    catalog = {
        record["url"]: (cache / component / name, record["sha256"])
        for component in ("visual-panda", "robotiq_2f85")
        for name, record in entries[component]["files"].items()
    }
    extra = Path(__file__).resolve().parents[1] / "configs/sequence-visual-assets.json"
    if extra.exists():
        for url, spec in json.loads(extra.read_text()).items():
            catalog[url] = cache / spec["component"] / spec["file"], spec["sha256"]
    if library:
        for url, spec in json.loads(extra.with_name("library-visual-assets.json").read_text()).items():
            catalog[url] = cache / spec["component"] / spec["file"], spec["sha256"]
    return catalog


def read_mesh(path):
    if path.suffix.lower() == ".dae":
        import collada

        model = collada.Collada(str(path))
        if model.assetInfo.upaxis != "Z_UP" or model.assetInfo.unitmeter != 1.0:
            raise ValueError("Expected a Z-up mesh in metres")
        for geom in model.scene.objects("geometry"):
            for p in geom.primitives():
                if isinstance(p, collada.lineset.BoundLineSet):
                    continue
                if isinstance(p, collada.polylist.BoundPolylist):
                    p = p.triangleset()
                if not isinstance(p, collada.triangleset.BoundTriangleSet):
                    raise ValueError(f"Unsupported surface in {path.name}")
                color = p.material.effect.diffuse[:3] if p.material else None
                normals = None if p.normal is None else p.normal[p.normal_index].reshape(-1, 3)
                yield p.vertex, p.vertex_index, normals, color
    elif path.suffix.lower() == ".stl":
        import trimesh

        mesh = trimesh.load_mesh(path, process=True)
        yield mesh.vertices, mesh.faces, None, None
    else:
        raise ValueError(f"Unsupported mesh type {path.suffix}")


def pack(recording, output, *, times=None, cache=Path(".cache"), web_root=None,
         library=False, data=None, mesh_cache=None, prepared=None):
    root = web_root or recording.parent.parent
    data = data or json.loads(recording.read_text())
    t = np.asarray(data["times"])
    if (
        not (library or data.get("full_task_recording") or data.get("native_sequence"))
        or len(t) != len(data["q"])
        or not np.isfinite(t).all()
        or np.any(np.diff(t) <= 0)
    ):
        raise ValueError("A measured full-task recording with increasing times is required")
    targets = times if times is not None else [k["time"] for k in data["keyframes"]]
    if not len(targets) or any(not t[0] <= x <= t[-1] for x in targets):
        raise ValueError("Requested frame outside measured time range")
    indices = list(dict.fromkeys(int(np.argmin(abs(t - x))) for x in targets))
    catalog = visual_catalog(cache, library=library)
    arrays, meshes, visuals, urdfs, sources = {}, {}, [], {}, {}
    worst = 0.0

    @lru_cache(None)
    def geometry(url):
        if url not in catalog:
            raise ValueError(f"No pinned visual asset for {url}")
        path, expected = catalog[url]
        if digest(path) != expected:
            raise ValueError(f"Visual asset hash mismatch: {path}")
        sources[url] = expected
        components = []
        if mesh_cache is not None and expected not in mesh_cache:
            mesh_cache[expected] = list(read_mesh(path))
        for vertices, faces, normals, rgb in (read_mesh(path) if mesh_cache is None else mesh_cache[expected]):
            key = "mesh" + str(len(meshes))
            arrays[key + "_v"] = np.asarray(vertices, dtype=np.float32)
            arrays[key + "_f"] = np.asarray(faces, dtype=np.int32)
            if normals is not None:
                arrays[key + "_n"] = np.asarray(normals, dtype=np.float32)
            meshes[key] = dict(file=path.name, color=rgb)
            components.append(key)
        if not components:
            raise ValueError(f"Empty visual mesh {path}")
        return components

    tools = {}
    for spec in data["instances"]:
        manifest = checked_path(root, spec["manifest"])
        meta = json.loads(manifest.read_text())
        if prepared and spec["id"] in prepared:
            urdf, expected = prepared[spec["id"]]
        else:
            urdf, expected = checked_path(manifest.parent, meta["urdf"]), meta["urdf_sha256"]
        urdfs[spec["id"]] = digest(urdf)
        if urdfs[spec["id"]] != expected:
            raise ValueError("URDF source hash mismatch")
        robot = Robot(
            urdf,
            floating_base=spec["floating_base"],
            locked_joints=spec.get("locked_joints"),
            base_pose=pose(spec["base_pose"]) if spec.get("base_pose") else None,
        )
        frames = []
        for index in indices:
            fk, error = measured_fk(robot, spec, data, index)
            frames.append(fk)
            worst = max(worst, error) if error is not None else None
        root_xml = ET.parse(urdf)
        if profile := spherical_tools(root_xml):
            tools[spec["id"]] = profile
        for link in root_xml.findall("link"):
            name = link.get("name")
            for v in link.findall("visual"):
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = origin(v)
                (shape,) = v.find("geometry")
                material = v.find("material")
                attrs = dict(
                    id=spec["id"],
                    link=name,
                    role=spec.get("role", "arm"),
                    kind=shape.tag,
                    material=material.get("name", "") if material is not None else "",
                    world=[(f[name] @ T).tolist() for f in frames],
                )
                if shape.tag == "mesh":
                    url = shape.get("filename")
                    if not url.startswith("https://"):
                        prefix, path = url.removeprefix("package://").split("/", 1)
                        url = meta["packages"][prefix].rstrip("/") + "/" + path
                    attrs.update(
                        meshes=geometry(url),
                        scale=list(map(float, shape.get("scale", "1 1 1").split())),
                    )
                elif shape.tag == "box":
                    attrs["size"] = list(map(float, shape.get("size").split()))
                elif shape.tag in ("cylinder", "sphere"):
                    attrs.update(
                        radius=float(shape.get("radius")), length=float(shape.get("length", "0"))
                    )
                else:
                    raise ValueError(f"Unsupported URDF visual {shape.tag}")
                visuals.append(attrs)
    if library and data.get("object"):
        obj = data["object"]
        poses = []
        for i in indices:
            point = data["positions"][i][obj["index"]]
            quat = obj["poses"][i][3:] if "poses" in obj else data["q"][i][-4:]
            poses.append(pose(dict(position=point, quaternion_xyzw=quat)).tolist())
        visuals.append(dict(id="object", role="free_furniture", link="object", kind="box",
                            material="wood", size=obj["size"], world=poses))
    if library and data["id"] == "dual_cito":
        # The Cartesian point model has no URDF. Show only its recorded sites.
        for side in ("left", "right"):
            tip = data["link_names"].index(side+"_link2")
            visuals.append(dict(id=side, role="point", link="site", kind="sphere", material="tool",
                                radius=.014, world=[pose(dict(position=data["positions"][i][tip])).tolist()
                                                   for i in indices]))
    embedded = any(s.get("role") in ("static_jig", "articulated_object") for s in data["instances"])
    for item in ([] if embedded else data.get("environment", [])):
        if item["type"] != "box":
            raise ValueError("Unknown fixture shape")
        visuals.append(
            dict(
                id="environment",
                role="fixture",
                link=item.get("name", "stand"),
                kind="box",
                size=item["size"],
                material="fixture",
                world=[pose(item).tolist()] * len(indices),
            )
        )
    info = dict(
        recording_id=data["id"],
        recording_sha256=digest(recording),
        plan_id=data.get("provenance", {}).get("plan_id"),
        times=t[indices].tolist(),
        indices=indices,
        visual_source="URDF visual + recorded fixtures",
        urdfs=urdfs,
        spherical_tools=tools,
        sources=sources,
        max_link_origin_error_m=worst,
    )
    if data.get("native_sequence"):
        info.update(execution_sha256=data["provenance"]["execution_sha256"],
                    native_indices=[data["native_indices"][i] for i in indices])
    scene = dict(info=info, meshes=meshes, visuals=visuals)
    if output is None:
        return scene, arrays
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, scene=json.dumps(scene, allow_nan=False), **arrays)
    return info


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("recording", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument(
        "--times", type=float, nargs="+", help="Seconds, nearest measured sample. Default: keyframes"
    )
    cli.add_argument("--cache", type=Path, default=Path(".cache"))
    cli.add_argument("--web-root", type=Path, help="URDF manifest root for sequence clips")
    cli.add_argument("--fetch", action="store_true", help="Fetch pinned visual assets if absent")
    args = cli.parse_args()
    if args.fetch:
        fetch_native_assets(args.cache, components=["visual-panda", "robotiq_2f85"])
    print(json.dumps(pack(args.recording, args.output, times=args.times, cache=args.cache,
                          web_root=args.web_root), indent=2))
