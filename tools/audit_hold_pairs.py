"""Verify selected ON/OFF trials directly from native traces without a web export."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_recording import write_json
from contact_transfer.margin_hold_study import disturbances, initial_certificate
from contact_transfer.perturbations import WrenchSchedule
from contact_transfer.spherical_tool import specification


def recorded_schedule(pulses):
    """Compare against the JSON representation saved with a native trace."""
    return json.loads(json.dumps(WrenchSchedule(pulses).to_list(), allow_nan=False))


def audit(root, cases):
    rows = []
    pairs = {}
    common = None
    ids = {}
    for case in cases:
        pulses = disturbances('object_urdf_panel', case)
        for mode in ('off','on'):
            folder = root/mode/case
            row = json.loads((folder/'summary.json').read_text())
            report = json.loads((folder/'result.json').read_text())
            source = report['source']
            path = folder/'native/execution.npz'
            trace = ExecutionTrace.load(path)
            m = trace.metadata
            if (row['native_trace_sha256'] != sha256(path.read_bytes()).hexdigest()
                    or row['case'] != case or row['robustness_enabled'] != (mode=='on')
                    or report['source_robustness_enabled'] != (mode=='on')
                    or source['point_tool_sha256'] != specification()['urdf_sha256']
                    or row['execution_passed'] != report['execution_passed']
                    or row['native_case_id'] != m['case_id'] or row['native_plan_id'] != m['plan_id']
                    or row['controller_configuration'] != m['controller_configuration']
                    or m['external_disturbances'] != recorded_schedule(pulses)
                    or m['object_equality_constraints_used'] or m['object_pose_prescribed']
                    or m['attachments'] or m['object_actuators'] or not m['contacts_enabled']):
                raise ValueError(f'Trial metadata mismatch for {case}/{mode}')
            if ids.setdefault(mode, m['plan_id']) != m['plan_id']:
                raise ValueError('Expected a single plan per refinement condition')
            current = {k:m[k] for k in ('case_id','engine_version','timestep','controller_configuration',
                                       'contact_settings','arm_models')}
            current.update(target_urdf=source['target_urdf_sha256'], tool=source['point_tool_sha256'],
                           initial_pose=trace.object_pose[0].tolist())
            if common is None:
                common = current
            if common != current:
                raise ValueError(f'Physical conditions changed at {case}/{mode}')
            cert = initial_certificate(source, pulses)
            if cert != row['initial_certificate'] or (mode=='on' and not cert['inside_initial_static_box']):
                raise ValueError('Invalid or unmatched initial certificate')
            pairs.setdefault(case, {})[mode] = cert['inside_initial_static_box']
            # Keep the full-resolution outcomes. Thin only the plot samples.
            resp = row['response']
            expected = np.array([sum((p.scale(t)*np.array(p.force_world_N) for p in pulses),
                                     start=np.zeros(3)) for t in resp['time_s']])
            if not np.allclose(resp['force_world_N'], expected, atol=1e-10, rtol=0):
                raise ValueError('Load schedule differs from plotted force')
            for name,value in resp.items():
                if isinstance(value, list):
                    resp[name] = value[::4]
            row['external_disturbances'] = m['external_disturbances']
            rows.append(row)
    return dict(shared=common, plan_ids=ids, inside_static_box=pairs, trials=rows,
                primary_comparison=dict(case='slow_up4') if 'slow_up4' in cases else None)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('root', type=Path)
    cli.add_argument('output', type=Path)
    cli.add_argument('--cases', nargs='+', default=['nominal','common_up1','slow_up4'])
    args = cli.parse_args()
    write_json(args.output, audit(args.root, args.cases))
