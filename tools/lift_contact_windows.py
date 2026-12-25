"""Separate existing contact gaps from losses after the scheduled disturbance."""
import argparse
import csv
from hashlib import sha256
from pathlib import Path

import numpy as np

from contact_transfer.full_recording import write_json
from report_sequences import digest, read_json

TOOLS = ('rby_pad_negative','rby_pad_positive','rby_contact_left_collision_','panda_tool_collision_')


def contact_flags(pairs, times, wrenches, n, dt):
    """Use the same contact names, second-geom force norm and threshold as replay_lift."""
    flags = np.zeros((n,4),bool)
    active = (pairs=='panel_collision_0').any(axis=1) & (np.linalg.norm(wrenches[:,3:],axis=1)>=.001)
    ticks = np.rint(times[active]/dt).astype(int)
    names = pairs[active]
    for j, tool in enumerate(TOOLS):
        flags[ticks[np.char.startswith(names,tool).any(axis=1)], j] = True
    return flags


def split_windows(flags, start, end):
    """Report missing contact-samples and time ticks with any required contact absent."""
    result = {}
    for k,a,b,required in [('pre',2000,start,4),('pulse',start,end,4),('post',end,6000,4),
                           ('handover',6000,len(flags),3)]:
        missing = ~flags[a:b,:required]
        gaps = np.flatnonzero(missing.any(axis=1))
        result[k] = dict(missed=missing.sum(axis=0).tolist(), ticks=len(gaps),
                         first_missing_tick=a+int(gaps[0]) if len(gaps) else None)
    return result


def measure(path, spec):
    start,end = [round(1000*t) for t in (spec['start_s'],spec['start_s']+spec['duration_s'])]
    with np.load(path,allow_pickle=False) as z:
        t = z['time']
        if t.shape!=(8001,) or not np.allclose(t,np.arange(len(t))*.001,atol=1.e-12,rtol=0.):
            raise ValueError('Unexpected sample grid')
        flags = contact_flags(z['contact_pair'],z['contact_time'],z['contact_wrench'],len(t),.001)
        h = sha256()
        # At the first pulse tick the panel and arm poses have not been advanced yet.
        for field in ('q','object_pose'):
            h.update(np.asarray(z[field][:start+1],dtype='<f8').tobytes())
    return dict(prefix_sha256=h.hexdigest(), trace_sha256=digest(path),
                windows=split_windows(flags,start,end))


def verify(table, trials):
    for mode, methods in trials.items():
        for method, rows in methods.items():
            cases = table[mode][method]
            if set(rows)!=set(cases):
                raise ValueError('Missing window comparison')
            for label, trial in rows.items():
                r = cases[label]
                windows = r['windows']
                loaded = np.sum([windows[k]['missed'] for k in ('pre','pulse','post')],axis=0)
                if (r['trace_sha256'] != trial['trace_sha256']
                        or loaded.tolist()+windows['handover']['missed']!=trial['missed_by_contact']):
                    raise ValueError('Contact counts or trace changed')
                if r['prefix_sha256']!=cases['nominal']['prefix_sha256']:
                    raise ValueError('Different pre-pulse states relative to the unforced baseline')


def export_csv(path, summary, windows):
    """Write one row per physical trial, keeping baselines identifiable."""
    columns = ('source_margin','solver','condition','peak_force_N','execution_passed',
               'moment_1Nm_passed','continuous_passed','minimum_retention','max_effort_ratio','saturated_samples',
               'peak_moment_Nm','min_external_normal_N','final_error_m',
               'missed_before','missed_during','missed_after','missed_handover','trace_sha256')
    with path.open('w', newline='') as handle:
        writer = csv.DictWriter(handle,fieldnames=columns,lineterminator='\n')
        writer.writeheader()
        for mode, methods in summary['ablation'].items():
            for method, trials in methods.items():
                for label, trial in trials.items():
                    spans = windows[mode][method][label]['windows']
                    force = 0.
                    if label!='nominal':
                        axis = 'xyz'.index(label[0])
                        force = summary['common_force_limits_N'][axis]*summary['protocol']['pulses']['fraction']
                    writer.writerow(dict(source_margin=mode, solver=method, condition=label, peak_force_N=force,
                        moment_1Nm_passed=trial['execution_passed'] and trial['peak_moment_Nm']<=1.,
                        missed_before=spans['pre']['ticks'], missed_during=spans['pulse']['ticks'],
                        missed_after=spans['post']['ticks'], missed_handover=spans['handover']['ticks'],
                        **{k:trial[k] for k in columns if k in trial}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    summary = read_json(args.output/'summary.json')
    table = {}
    for mode, methods in summary['ablation'].items():
        for method,rows in methods.items():
            folder = args.output/'ablation'/mode/method
            table.setdefault(mode,{})[method] = {k:measure(folder/k/'execution.npz',
                summary['protocol']['pulses']) for k in rows}
    verify(table,summary['ablation'])
    write_json(args.output/'windows.json',table)
    export_csv(args.output/'outcomes.csv',summary,table)


if __name__=='__main__':
    main()
