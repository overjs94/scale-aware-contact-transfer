"""Replay identical 2F-85 motor inputs with and without pad/block collisions."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from contact_transfer.robotiq import (
    calibration_id, grip_geometry, run_native_clamp, solve_native_aperture,
)


def clearance_sweep(directory, duration=.05):
    """Start out of contact. Replay the unmodified hold command without a table.

    These are diagnostic trials, including misses. They do not qualify a
    grasp controller or prescribe any object motion during the rollout.
    """
    root = ET.parse(directory/'scene.xml').getroot()
    world = root.find('worldbody')
    world.remove(world.find("body[@name='calibration_fixture']"))
    hand = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    model = mj.MjModel.from_xml_path(str(directory/'scene.xml'))
    block = model.geom('calibration_block')
    width = 2*block.size[1]
    record = json.loads((directory/'control.json').read_text())
    steps = round(duration/model.opt.timestep)
    rows = []
    for clearance in (.0005,.001,.002,.004):
        q, geometry = solve_native_aperture(hand,mj.MjData(hand),width+clearance)
        data = mj.MjData(model)
        for j in range(hand.njnt):
            data.joint(hand.joint(j).name).qpos[0] = q[hand.jnt_qposadr[j]]
        mj.mj_forward(model,data)
        pads = grip_geometry(model,data)['pad_geoms']
        z0 = data.joint('calibration_free').qpos[2]
        if any(block.id in c.geom for c in data.contact):
            raise RuntimeError('Clearance trial did not start separated')
        forces = np.zeros((steps,2))
        for i in range(steps):
            data.ctrl[0] = record[i]['motor_position_command']
            mj.mj_step(model,data)
            forces[i] = pad_forces(model,data,block.id,pads)
        if any(w.number for w in data.warning) or not np.isfinite(data.qpos).all():
            raise RuntimeError('Invalid clearance simulation')
        bilateral = np.flatnonzero(np.min(forces,axis=1)>0.)
        rows.append(dict(initial_total_clearance_m=float(geometry['aperture']-width),
                         initial_block_contacts=0, duration_s=steps*model.opt.timestep,
                         first_bilateral_force_s=(float(bilateral[0]*model.opt.timestep)
                                                  if len(bilateral) else None),
                         drop_m=float(z0-data.joint('calibration_free').qpos[2]),
                         last_normal_N=forces[-1].tolist()))
    return rows


def pad_forces(model,data,block_id,pads):
    forces = np.zeros(2)
    for j,c in enumerate(data.contact):
        if block_id not in c.geom:
            continue
        other = c.geom[1] if c.geom[0] == block_id else c.geom[0]
        side = next((k for k, group in enumerate(pads) if other in group), None)
        if side is None:
            raise RuntimeError('Non-pad contact confounds free fall')
        f = np.zeros(6)
        mj.mj_contactForce(model,data,j,f)
        forces[side] += f[0]
    return forces


def run_pair(directory, duration=.05):
    directory = Path(directory)
    report = json.loads((directory/'report.json').read_text())
    record = json.loads((directory/'control.json').read_text())
    if not report['passed']:
        raise RuntimeError("Native clamp calibration failed")
    root = ET.parse(directory/'scene.xml').getroot()
    block = root.find(".//body[@name='calibration_fixture']")
    if block.find('freejoint') is None or block.get('mocap') == 'true':
        raise ValueError("Expected a free calibration block")
    if any(e.tag not in {'connect','joint'} or 'calibration_fixture' in e.attrib.values()
           for e in root.findall('equality/*')):
        raise ValueError("Unexpected equality in the clamp scene")
    pad_bodies = [b.get('name') for b in root.iter('body')
                  if any(g.get('name') in {'left_pad1','right_pad1','left_pad2','right_pad2'}
                         for g in b.findall('geom'))]
    if len(pad_bodies) != 2:
        raise ValueError("Expected two pad bodies")
    results = {}
    for enabled in (True, False):
        if not enabled:
            for body in pad_bodies:
                ET.SubElement(root.find('contact'), 'exclude', body1=body, body2='calibration_fixture')
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        d = mj.MjData(m)
        for name, value in report['initial_joint_positions'].items():
            d.joint(name).qpos[0] = value
        mj.mj_forward(m, d)
        block_id = m.geom('calibration_block').id
        z0 = d.joint('calibration_free').qpos[2]
        pads = grip_geometry(m,d)['pad_geoms']
        steps = round(duration / m.opt.timestep)
        if not 1 <= steps < len(record):
            raise ValueError('Invalid duration for clamp recording')
        forces = np.zeros((steps, 2))
        for i in range(steps):
            d.ctrl[0] = record[i]['motor_position_command']
            mj.mj_step(m,d)
            forces[i] = pad_forces(m,d,block_id,pads)
        if any(w.number for w in d.warning) or not np.isfinite(d.qpos).all():
            raise RuntimeError('Invalid simulation state')
        results['pads_on' if enabled else 'pads_off'] = dict(
            drop_m=float(z0-d.joint('calibration_free').qpos[2]),
            mean_normal_N=forces.mean(axis=0).tolist(), peak_normal_N=float(forces.max()))
    ballistic = -m.opt.gravity[2]*m.opt.timestep**2*steps*(steps+1)/2
    on,off = results['pads_on'],results['pads_off']
    passed = (ballistic > .005 and abs(on['drop_m']) < .001 and min(on['mean_normal_N']) > 0
              and off['peak_normal_N'] == 0 and abs(off['drop_m']-ballistic) < 1e-6)
    return dict(scope='given initial grasp, native Robotiq calibration block, identical command replay',
                passed=bool(passed), mujoco=mj.__version__, input_id=report['input_id'],
                mass_kg=report['settings']['calibration_object_mass_kg'], dt_s=m.opt.timestep,
                duration_s=steps*m.opt.timestep, expected_discrete_free_fall_m=float(ballistic),
                calibration_last_second_mean_N=report['mean_jaw_force_N'], **results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', type=Path, default=Path('.cache/robotiq_2f85'))
    parser.add_argument('--directory', type=Path, default=Path('outputs/robotiq_2f85'))
    parser.add_argument('--reuse', action='store_true')
    args = parser.parse_args()
    if not args.reuse:
        run_native_clamp(args.assets, args.directory)
    result = run_pair(args.directory)
    if result['input_id'] != calibration_id(args.assets):
        raise ValueError('Stale calibration')
    result['separated_initial_state_diagnostics'] = clearance_sweep(args.directory)
    print(json.dumps(result, indent=2, allow_nan=False))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
