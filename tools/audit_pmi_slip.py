"""Estimate tangential slip from realized motion at each loaded sphere/panel contact.

The world contact point at k identifies a material point on each body. Advect
both by the measured rigid transformations over one physics step. This includes
rolling. Differencing successive collision points would also count patch motion.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_recording import write_json


def advect(point,position,rotation,k):
    local = np.einsum('nji,nj->ni',rotation[k],point-position[k])
    return position[k+1]+np.einsum('nij,nj->ni',rotation[k+1],local)


def tangential(displacement,normal):
    return displacement-normal*np.sum(displacement*normal,axis=1,keepdims=True)


def audit(directory,start,stop,threshold=.1):
    import mujoco as mj
    folder = directory/'native'
    report = json.loads((directory/'result.json').read_text())
    trace = ExecutionTrace.load(folder/'execution.npz')
    scene = folder/'scene.xml'
    if (sha256(scene.read_bytes()).hexdigest()!=trace.metadata['scene_sha256']
            or trace.metadata['plan_id']!=report['native']['plan_id']
            or trace.metadata['case_id']!=report['native']['case_id']):
        raise ValueError('Scene or run identity mismatch')
    if not 0<=start<stop<=trace.time[-1] or not np.isfinite(threshold) or threshold<0:
        raise ValueError('Invalid time window or normal force threshold')
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    qadr = np.array([model.joint(name).qposadr[0] for name in trace.metadata['joint_names']])
    objects = trace.metadata['object_names']
    if len(objects)!=1:
        raise ValueError('Expected one rigid panel')
    panel = model.body(objects[0]).id
    obj = trace.object_pose[:,0]
    obj_rot = Rotation.from_quat(obj[:,3:]).as_matrix()
    # Identify every enabled sphere contacting the measured object.
    pairs = trace.contact_pair
    hits = {}
    for a,b in np.unique(pairs,axis=0):
        for sphere,other in [(a,b),(b,a)]:
            tip = model.geom(sphere)
            if (tip.type[0]==mj.mjtGeom.mjGEOM_SPHERE and model.geom(other).bodyid[0]==panel
                    and tip.bodyid[0]!=panel):
                hits.setdefault(str(sphere),[]).append((a,b))
    if not hits:
        raise ValueError('No sphere / panel pairs in this trace')
    bodies = [model.geom(name).bodyid[0] for name in hits]
    grid = trace.time
    first = np.searchsorted(grid,start)
    end = min(len(grid)-1,np.searchsorted(grid,stop,side='right')-1)
    if end<=first:
        raise ValueError('Empty sample window')
    pos = np.empty((end-first+1,len(bodies),3))
    rot = np.empty(pos.shape+(3,))
    for i,q in enumerate(trace.q[first:end+1]):
        data.qpos[qadr] = q
        mj.mj_kinematics(model,data)
        pos[i] = data.xpos[bodies]
        rot[i] = data.xmat[bodies].reshape(-1,3,3)
    force = np.sum(trace.contact_wrench[:,3:]*trace.contact_normal,axis=1)
    rows = {}
    for j,(name,geoms) in enumerate(hits.items()):
        pair_mask = np.logical_or.reduce([np.all(pairs==pair,axis=1) for pair in geoms])
        mask = (pair_mask & (trace.contact_time>=grid[first]) &
                (trace.contact_time<grid[end]) & (force>threshold))
        k = np.searchsorted(grid,trace.contact_time[mask])
        if (not len(k) or not np.array_equal(grid[k],trace.contact_time[mask])
                or len(np.unique(k))!=len(k)):
            raise ValueError('Expected one point per loaded sphere and time sample')
        world = trace.contact_position[mask]
        tip_next = advect(world,pos[:,j],rot[:,j],k-first)
        obj_next = advect(world,obj[:,:3],obj_rot,k)
        delta = tangential(tip_next-obj_next,trace.contact_normal[mask])
        length = 1.e3*np.linalg.norm(delta,axis=1)
        speed = length/(grid[k+1]-grid[k])
        rows[name] = dict(loaded_cells=len(k),coverage=len(k)/(end-first),
                          cumulative_mm=length.sum(),rms_mm_s=np.sqrt(np.mean(speed**2)),
                          p95_mm_s=np.percentile(speed,95),peak_mm_s=speed.max())
    return dict(plan_id=trace.metadata['plan_id'],window_s=[grid[first],grid[end]],
                total_cells=int(end-first),normal_threshold_N=threshold,tools=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--start',type=float,required=True)
    parser.add_argument('--stop',type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    write_json(args.output,audit(args.run,args.start,args.stop))
