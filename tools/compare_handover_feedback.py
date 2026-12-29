"""Isolate admittance decay on the negative-Y paired trial, holding the plan fixed."""
import argparse
from pathlib import Path

import numpy as np

from benchmark_pmi_handover import METHODS, SUPPORT, protocol
from contact_transfer.execution import ExecutionTrace
from contact_transfer.full_recording import write_json
from contact_transfer.transfer_lift import GROUPS, MobileCase, measured_envelopes
from replay_lift import run
from report_sequences import native, read_json, same


def compare(root, variations, output, case, seconds, *, audit_only=False):
    if not np.isfinite(seconds) or seconds <= 0 or seconds == .4:
        raise ValueError('Choose a positive time constant different from 0.4 s')
    records, config, cases = protocol(root,case)
    check = 'pulse_negative'
    pulse = cases[check]['disturbances'][0]
    values = {}
    labels = ['time_s','force_y_N']
    fields = ('case_id','plan_id','initial_pose_sha256','compiled_model_sha256',
              'engine_version','control','actuator_modes','native_point_mu','external_disturbances')
    for m in METHODS:
        folder = root/f'{SUPPORT[case]}-{m}'
        if not audit_only:
            run(folder,output/m/check,records[m]['config'],control='admittance',match_point_mu=True,
                admittance_time_constant_s=seconds,**cases[check])
        for path, tau in ((variations/m/check,.4), (output/m/check,seconds)):
            result, _ = native(folder,case,m,records[m],control='admittance',material=True,
                               run_folder=path,admittance_time_constant_s=tau)
            if result['plan_id'] != records[m]['execution_plan_id']:
                raise ValueError('Wrong handover plan')
            trace = ExecutionTrace.load(path/'execution.npz')
            same(trace.metadata, result, ('external_disturbances',))
            applied, = result['external_disturbances']
            np.testing.assert_allclose(applied['force_world_N'],pulse.force_world_N,rtol=1.e-9,atol=0.)
            if (applied['body'] != pulse.body or applied['start'] != pulse.start
                    or applied['duration'] != pulse.duration or applied['profile'] != 'sin_squared'
                    or any(applied['moment_world_Nm']) or any(applied['point_body_m'])
                    or trace.metadata.get('initial_translation_offsets_world_m')):
                raise ValueError('Unexpected perturbation')
            histories = {}
            measured_envelopes(MobileCase.load().data,records[m]['source'],trace,histories=histories)
            t,moment,_ = histories[GROUPS[0]]
            active = t < config['window_s'][1]
            net = np.max(np.abs(moment[active]),axis=1)
            times,_,force = histories[GROUPS[2]]
            np.testing.assert_array_equal(t[active],times)
            if not values:
                columns = [times, np.array([pulse.scale(x) for x in times])*pulse.force_world_N[1]]
                reference = result
            same(reference, result, [k for k in fields if k != 'plan_id'])
            if tau == .4:
                baseline = result
            else:
                same(baseline,result,fields)
            np.testing.assert_array_equal(times, columns[0])
            key = f'{m}_{tau:g}'
            labels.extend([key+'_moment_Nm',key+'_support_N'])
            columns.extend([net,force[:,2]])
            values[key] = dict(execution_passed=result['execution_passed'],
                               minimum_loaded_fraction=min(result['loaded_contact_fractions']),
                               peak_moment_Nm=float(net.max()), peak_time_s=float(times[net.argmax()]),
                               peak_support_N=float(force[:,2].max()), trace_sha256=result['execution_sha256'])
    output.mkdir(parents=True,exist_ok=True)
    np.savetxt(output/'feedback.csv',np.column_stack(columns),delimiter=',',fmt='%.9g',
               header=','.join(labels),comments='')
    write_json(output/'feedback.json',values)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('root','variations','output'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--case',choices=SUPPORT,default='mix')
    parser.add_argument('--seconds',type=float,default=.2)
    parser.add_argument('--audit-only',action='store_true')
    args = parser.parse_args()
    compare(**vars(args))
