import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('report_sequences',Path('tools/report_sequences.py'))
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


@pytest.mark.parametrize('field',['initial_sha256','steps','nx','ng','structure','method'])
def test_pair_rejects_changed_inputs(field):
    row=dict(index=0,steps=4,initial_sha256='abc',nx=9,ng=6,method='motion_cost',
             structure=dict(formulation='fixed_mode_to',unresolved_cells={}))
    a=dict(support='Panda',source={},intervals=[row])
    audit.check_pair(a,a)
    with pytest.raises(ValueError,match=field):
        audit.check_pair(a,dict(a,intervals=[dict(row,**{field:'different'})]))


def test_repeat_check_includes_impulses(tmp_path):
    a,b=tmp_path/'trial',tmp_path/'repeat'
    for d in (a,b):
        d.mkdir()
        np.savez(d/'interval0.npz',q=[.5],impulse_left=[.1])
    assert audit.compare_decisions(a,b,1)==0.
    np.savez(b/'interval0.npz',q=[.5],impulse_left=[.11])
    with pytest.raises(ValueError,match='impulse_left'):
        audit.compare_decisions(a,b,1)


@pytest.mark.parametrize('count',[0,2])
def test_candidate_replay_requires_unique_accepted_assignment(tmp_path,count):
    import json
    mod = importlib.util.spec_from_file_location('recorded',Path('tools/export_full_recording.py'))
    recording = importlib.util.module_from_spec(mod)
    mod.loader.exec_module(recording)
    folder = tmp_path/'panel/full'
    folder.mkdir(parents=True)
    item = dict(types=list('PPP'),assignment=[0,1,2])
    selection = dict(accepted_candidates=[item]*count)
    (folder/'result.json').write_text(json.dumps(dict(selection=selection)))
    with pytest.raises(ValueError,match='one accepted assignment'):
        recording.load_recorded_plan(tmp_path,'panel',model_directory=tmp_path/'models',
                                     accepted_candidate='PPP_012')


def test_integration_replay_rejects_silent_scheme_or_seed_switch(monkeypatch):
    from types import SimpleNamespace
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from replay_sequence import check_update
    from audit_integration import compare_inputs
    row=dict(index=0,start='a',end='b',steps=16,nx=60,ng=40,actual_update='contact_pmi',
             endpoints_sha256='xy',initial_sha256='seed')
    plan=dict(task='panel',input_report_sha256='archive',keyframes=2,backend='ci-ddp',policy='auto',
              configuration_update='contact_pmi',fixed_sites=True,seed='smooth',budget=180,intervals=[row])
    r=SimpleNamespace(objective_mode='motion_cost',configuration_update='contact_pmi',
        continuation=dict(interval_backend='ci-ddp',initial_seed='smooth',fixed_sites=True))
    check_update(plan,row,r)
    r.configuration_update='contact_coordinate_midpoint'
    with pytest.raises(ValueError,match='Unmatched integration'):
        check_update(plan,row,r)
    alternative=dict(plan,configuration_update='independent_se3',intervals=[dict(row,ng=45)])
    compare_inputs(plan,alternative)
    with pytest.raises(ValueError,match='initial_sha256'):
        compare_inputs(plan,dict(alternative,intervals=[dict(row,initial_sha256='different')]))
    with pytest.raises(ValueError,match='ng'):
        compare_inputs(plan,dict(plan,intervals=[dict(row,ng=45)]))
