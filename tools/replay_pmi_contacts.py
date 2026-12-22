"""Matched full-episode MuJoCo test. Replace just two archived moving intervals."""
import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

from compare_pmi_contacts import ARCHIVE, ROOT, SCHEME
from contact_transfer.full_recording import load_interval
from contact_transfer.full_trajectory import interval_contacts
from contact_transfer.full_validation import validate_interval
from export_full_recording import load_recorded_plan
from replay_sequence import execute


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--scc',type=Path,help='SCC interval folder. Omit for original mass-root plans.')
    args = ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    p,keys,solutions,contacts,_ = load_recorded_plan(ROOT,'panel',model_directory=args.output/'models')
    (p.directory/'dense-reference.npz').unlink(missing_ok=True)
    solutions,contacts = list(solutions),list(contacts)
    replacements = {}
    for idx,folder in [(1,'sylvester'),(2,'syl-refresh')]:
        bounds = np.stack([keys[idx].q,keys[idx+1].q])
        identity = sha256(bounds.astype('<f8').tobytes()).hexdigest()
        path = (args.scc or ARCHIVE/folder)/f'interval{idx}.npz'
        r = load_interval(path,identity)
        expected = SCHEME if args.scc else 'contact_pmi_root_sylvester'
        if (r.configuration_update!=expected or len(r.dt)!=len(solutions[idx].dt)
                or not np.isfinite(r.q).all() or np.max(abs(r.q[[0,-1]]-bounds))>2.e-5):
            raise ValueError('Unmatched interval')
        cs = interval_contacts(p,idx,keys[idx],len(r.dt))
        if not validate_interval(p,r,cs)['passed']:
            raise ValueError('Replaced interval failed native validation')
        replacements[idx] = dict(sha256=sha256(path.read_bytes()).hexdigest(),
                                 backend=r.continuation['interval_backend'],mode=r.objective_mode,
                                 configuration_update=expected)
        contacts[idx],solutions[idx] = cs,r
    scope = dict(replacements=replacements,full_reoptimization=False,
                 archived_indices=sorted(set(range(len(solutions)))-set(replacements)),
                 input_report_sha256=sha256((ROOT/'panel/full/result.json').read_bytes()).hexdigest())
    return execute(p,keys,solutions,contacts,args.output,scope,'panel','mixed','pmi_root_eigen')


if __name__=='__main__':
    raise SystemExit(0 if main() else 1)
