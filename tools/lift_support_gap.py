"""Separate loss of load from geometric separation at the external spherical support."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from contact_transfer.full_recording import write_json
from report_sequences import digest, read_json


def sphere_box_gap(center, half_extents, radius):
    """Signed distance, for a sphere center expressed in the box frame."""
    delta = np.abs(center) - half_extents
    return (np.linalg.norm(np.maximum(delta,0.),axis=-1)
            + np.minimum(np.max(delta,axis=-1),0.) - radius)


def support_history(model, path):
    """Restore recorded kinematics only. Do not step or evaluate the contact solver."""
    import mujoco as mj
    tip = model.geom('panda_tool_collision_0')
    panel = model.geom('panel_collision_0')
    if (tip.type[0]!=mj.mjtGeom.mjGEOM_SPHERE or panel.type[0]!=mj.mjtGeom.mjGEOM_BOX
            or model.body(panel.bodyid[0]).name!='panel'):
        raise ValueError('Expected a spherical tool and a box panel')
    sl = slice(2000,6000)
    with np.load(path,allow_pickle=False) as trace:
        meta = json.loads(str(trace['metadata_json']))
        if meta['timestep']!=.001 or meta['object_names']!=['panel','rby_urdf_base']:
            raise ValueError('Unexpected support grid or objects')
        q,pose = trace['q'][sl],trace['object_pose'][sl]
        np.testing.assert_allclose(trace['time'][sl], np.arange(2000,6000)*.001,atol=1.e-12,rtol=0)
        pairs = trace['contact_pair']
        match = (pairs==tip.name).any(axis=1) & (pairs==panel.name).any(axis=1)
        tick = np.rint(trace['contact_time'][match]*1000).astype(int)-2000
        mask = (tick>=0)&(tick<len(q))
        tick = tick[mask]
        measured = trace['contact_gap'][match][mask]
        force = np.linalg.norm(trace['contact_wrench'][match][mask,3:],axis=1)
    state = np.empty((len(q),model.nq))
    columns = [model.joint(name).qposadr[0] for name in meta['joint_names']]
    state[:,columns] = q
    for i, name in enumerate(meta['object_names']):
        j = model.body(name).jntadr[0]
        if model.jnt_type[j]!=mj.mjtJoint.mjJNT_FREE:
            raise ValueError('Expected a free root')
        a = model.jnt_qposadr[j]
        state[:,a:a+7] = pose[:,i][:,[0,1,2,6,3,4,5]]
        columns.extend(range(a,a+7))
    if sorted(columns)!=list(range(model.nq)) or len(np.unique(tick))!=len(tick) or not len(tick):
        raise ValueError('Incomplete coordinates or unexpected sphere contact count')
    data = mj.MjData(model)
    center = np.empty((len(q),3))
    body = tip.bodyid[0]
    for k,row in enumerate(state):
        data.qpos[:] = row
        mj.mj_kinematics(model,data)
        center[k] = data.xpos[body]+data.xmat[body].reshape(3,3)@tip.pos
    local = Rotation.from_quat(pose[:,0,3:]).inv().apply(center-pose[:,0,:3])
    local = Rotation.from_quat(panel.quat[[1,2,3,0]]).inv().apply(local-panel.pos)
    gaps = sphere_box_gap(local,panel.size,tip.size[0])
    error = np.max(abs(gaps[tick]-measured))
    if not 0. <= error < 1.e-9:
        raise ValueError('Restored geometry disagrees with recorded contact distances')
    loaded = np.zeros(len(q),dtype=bool)
    loaded[tick] = force>=.001
    return gaps,loaded,float(error)


def summarize(gaps, loaded, start, end):
    """Report positive distance and absent load independently in each interval."""
    result = {}
    for name,a,b in [('pre',2000,start),('pulse',start,end),('post',end,6000)]:
        span = slice(a-2000,b-2000)
        d = gaps[span]
        no_load = ~loaded[span]
        separated = d>0.
        result[name] = dict(missing=int(no_load.sum()), separated=int(separated.sum()),
                            unloaded_touch=int((no_load & ~separated).sum()),
                            max_signed_gap_m=float(d.max()), peak_tick=a+int(np.argmax(d)))
    return result


def main():
    import mujoco as mj
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    root = args.output
    summary = read_json(root/'summary.json')
    spec = summary['protocol']['pulses']
    start,end = [round(t*1000) for t in (spec['start_s'],spec['start_s']+spec['duration_s'])]
    results = {}
    model = None
    for mode, methods in summary['ablation'].items():
        for method,rows in methods.items():
            for label, trial in rows.items():
                folder = root/'ablation'/mode/method/label
                path = folder/'execution.npz'
                if model is None:
                    model = mj.MjModel.from_xml_path(str(folder/'scene.xml'))
                    identity = trial['model']
                if trial['model']!=identity or trial['trace_sha256']!=digest(path):
                    raise ValueError('Unmatched compiled scene or trace')
                gaps,loaded,error = support_history(model,path)
                if int((~loaded).sum())!=trial['missed_by_contact'][3]:
                    raise ValueError('Unmatched external support retention')
                windows = summarize(gaps,loaded,start,end)
                results.setdefault(mode,{}).setdefault(method,{})[label] = dict(
                    trace_sha256=trial['trace_sha256'], max_distance_error_m=error,windows=windows)
    write_json(root/'gaps.json',results)


if __name__=='__main__':
    main()
