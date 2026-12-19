"""Author a two-tray free box from the existing physical grasp fixture."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "src/contact_transfer/scenarios"
CASE = ROOT / "free_articulated"


def vector(values):
    return " ".join(f"{v:.12g}" for v in values)


def shell(link, components, mass):
    # Non-overlapping rectangular solids with uniform density within each link.
    xyz = np.array([center for _, center, size, _ in components])
    sides = np.array([size for _, center, size, _ in components])
    volumes = np.prod(sides, axis=1)
    masses = mass * volumes / volumes.sum()
    com = masses @ xyz / mass
    inertia = np.zeros((3, 3))
    for m, d, r in zip(masses, sides, xyz - com):
        inertia += m * (np.diag((d @ d - d * d) / 12) + (r @ r) * np.eye(3) - np.outer(r, r))
    link.clear()
    properties = ET.SubElement(link, "inertial")
    ET.SubElement(properties, "origin", xyz=vector(com))
    ET.SubElement(properties, "mass", value=str(mass))
    ET.SubElement(
        properties,
        "inertia",
        **{
            "i" + a + b: f"{inertia[i, j]:.15g}"
            for i, a in enumerate("xyz")
            for j, b in enumerate("xyz")
            if j >= i
        },
    )
    for name, center, size, metal in components:
        for mode in ("visual", "collision"):
            node = ET.SubElement(link, mode, name=name + "_" + mode)
            ET.SubElement(node, "origin", xyz=vector(center))
            ET.SubElement(ET.SubElement(node, "geometry"), "box", size=vector(size))
            if mode == "visual":
                material = ET.SubElement(node, "material", name="handle_metal" if metal else "wood")
                ET.SubElement(material, "color", rgba=".28 .33 .36 1" if metal else ".65 .39 .18 1")


def tray(x, side, depth, t):
    L, W = 0.5, 0.32
    h = depth - t
    pieces = [("skin", [x, 0, side * (depth - t / 2)], [L, W, t], False)]
    for direction, sign in [("minus", -1), ("plus", 1)]:
        pieces.extend(
            [
                ("end_" + direction, [x + sign * (L - t) / 2, 0, side * h / 2], [t, W, h], False),
                ("rail_" + direction, [x, sign * (W - t) / 2, side * h / 2], [L - 2 * t, t, h], False),
            ]
        )
    return pieces


def generate(root=ROOT):
    destination = root / "free_articulated"
    destination.mkdir(parents=True, exist_ok=True)
    (root / "certified_sources").mkdir(parents=True, exist_ok=True)
    case = json.loads((CASE / "free_box_lid.json").read_text())
    sites = json.loads((ROOT / "certified_sources/box.json").read_text())
    scale = case["source_to_target_scale"]
    tree = ET.parse(CASE / "box_lid.urdf")
    tree.getroot().set("name", "clamshell")
    depth = 0.10
    base = tray(0, -1, depth, 0.016) + [
        ("base_handle", [-0.32, 0, -depth / 2], [0.04, 0.04, 0.06], True),
        ("connector", [-0.275, 0, -depth / 2], [0.05, 0.016, 0.018], True),
    ]
    lid = tray(0.25, 1, depth, 0.008) + [
        ("lid_handle", [0.4, 0, depth + 0.03], [0.04, 0.04, 0.06], True)
    ]
    for name, parts, mass in [("base", base, 1.75), ("moving", lid, 0.75)]:
        link = tree.find(f"link[@name='{name}']")
        shell(link, parts, mass)
        link.set("name", name)
    tree.find("joint/origin").set("xyz", "-0.25 0 0")
    ET.indent(tree)
    tree.write(destination / "clamshell.urdf", encoding="utf-8", xml_declaration=True)
    case["object_urdf"] = "clamshell.urdf"
    case["variant"] = "clamshell"
    # Installation change for reach at 60 degrees. No controller or limit edits.
    opening_arm = next(a for a in case["arms"] if a["group_id"] == "moving_manipulation")
    opening_arm["robot_base"][0] = 0.04
    # Move each source patch as a rigid set. Recompute the contracted anchors
    # through the same adapter used by the original box.
    dz = {"base_grasp": -depth / 2, "base_support": 0.0, "moving_manipulation": depth - 0.01}
    for group in case["dense_source_groups"]:
        for point in group["points_m"]:
            point[2] += dz[group["group_id"]] / scale
    for group in sites["groups"]:
        delta = dz[group["group_id"]] / scale
        group["anchor_m"][2] += delta
        for site in group["sites"]:
            site["position_m"][2] += delta
    for path, content in [
        (destination / "clamshell.json", case),
        (root / "certified_sources/clamshell.json", sites),
    ]:
        path.write_text(json.dumps(content, indent=2) + "\n")


if __name__ == "__main__":
    generate()
