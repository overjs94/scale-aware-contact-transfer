"""One authoritative sphere/stem/TCP assembly for every full-scenario P arm."""
from copy import deepcopy
import hashlib
from importlib.resources import files
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .robot import Robot


def canonical_path(*, archived=False):
    name = "spherical_tip_165.urdf" if archived else "spherical_tip.urdf"
    return Path(str(files("contact_transfer").joinpath("models/tools", name)))


def archived_tool(manifest):
    """Only exact known URDF digests can request replay of the historical tool."""
    digests = {item.get("point_tool_profile", {}).get("urdf_sha256")
               for item in manifest.get("specs", ()) if item.get("kind") == "P"}
    if not digests or digests == {specification()["urdf_sha256"]}:
        return False
    if digests == {specification(archived=True)["urdf_sha256"]}:
        return True
    raise ValueError("Unknown or inconsistent spherical tool in the planning manifest")


def specification(*, archived=False):
    """Read geometry, inertia and EE bias from URDF, never robot tables."""
    path=canonical_path(archived=archived);robot=Robot(path);root=ET.parse(path).getroot()
    return dict(id='shared_spherical_tip',urdf_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                radius_m=float(root.find("link[@name='tool']/collision/geometry/sphere").get('radius')),
                ee_to_tip=robot.fk(robot.neutral(),'tip').tolist(),
                ee_to_sphere_center=robot.fk(robot.neutral(),'tool').tolist(),
                mass_kg=sum(link.mass for link in robot.tree.links.values()),
                contact_point='leading sphere surface, local +Z',license='Apache-2.0')


def mount(arm,destination,*,ee_frame='panda_link8',archived=False,link_names=None,
          replace_hand_mount=None):
    """Replace descendants of the declared EE by the exact same tool subtree.

    `arm` is a numerical Robot. Its robot joints, base pose and inertias are
    preserved by default. For a removable hand, replace its body and descendants
    and orient the bare flange using the outgoing URDF tool joint.
    """
    if ee_frame not in arm.tree.links:raise ValueError('Unknown EE frame '+ee_frame)
    root=ET.parse(arm.path).getroot();removed=set();frontier={ee_frame}
    if replace_hand_mount is not None:
        adapter = root.find(f"joint[@name='{replace_hand_mount}']")
        if (adapter is None or adapter.get('type') != 'fixed'
                or adapter.find('parent').get('link') != ee_frame):
            raise ValueError('Expected a fixed tool on the removable hand')
        rpy = adapter.find('origin').get('rpy', '0 0 0')
        hand = root.find(f"link[@name='{ee_frame}']")
        for element in list(hand):
            hand.remove(element)
    while frontier:
        children={j.find('child').get('link') for j in root.findall('joint') if j.find('parent').get('link') in frontier}
        removed|=children;frontier=children
    for element in list(root):
        if element.tag=='link' and element.get('name') in removed or element.tag=='joint' and element.find('child').get('link') in removed:root.remove(element)
    if replace_hand_mount is not None:
        flange = ee_frame + '_tool_flange'
        ET.SubElement(root,'link',name=flange)
        j=ET.SubElement(root,'joint',name=flange+'_mount',type='fixed')
        ET.SubElement(j,'parent',link=ee_frame)
        ET.SubElement(j,'child',link=flange)
        ET.SubElement(j,'origin',rpy=rpy)
        ee_frame=flange
    tool=ET.parse(canonical_path(archived=archived)).getroot()
    aliases=link_names or {}
    for link in tool.findall('link'):
        link.set('name',aliases.get(link.get('name'),link.get('name')))
    for joint in tool.findall('joint'):
        for ref in (joint.find('parent'),joint.find('child')):
            ref.set('link',aliases.get(ref.get('link'),ref.get('link')))
    for element in tool:
        if element.tag=='link' and element.get('name')!='tool_flange':
            if root.find(f"link[@name='{element.get('name')}']") is not None:raise ValueError('Tool link name collides with retained arm')
            root.append(deepcopy(element))
        elif element.tag=='joint':
            joint=deepcopy(element)
            if joint.find('parent').get('link')=='tool_flange':joint.find('parent').set('link',ee_frame)
            root.append(joint)
    out=Path(destination);out.parent.mkdir(parents=True,exist_ok=True);ET.indent(root);out.write_bytes(ET.tostring(root,encoding='utf-8',xml_declaration=True))
    robot=Robot(out,base_pose=arm.base_pose);q=robot.neutral();bias=np.linalg.inv(robot.fk(q,ee_frame))@robot.fk(q,aliases.get('tip','tip'));spec=specification(archived=archived)
    if not np.allclose(bias,spec['ee_to_tip'],atol=1e-12):raise RuntimeError('Shared sphere EE bias was not preserved')
    spec.update(ee_frame=ee_frame,prepared_urdf_sha256=hashlib.sha256(out.read_bytes()).hexdigest())
    out.with_suffix('.tool.json').write_text(json.dumps(spec,indent=2)+'\n');return robot,spec
