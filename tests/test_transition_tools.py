"""Scope, provenance and model checks for partial transition comparisons."""
import hashlib
import importlib
import json
from pathlib import Path

import pytest


@pytest.fixture
def command(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    return importlib.import_module


def test_partial_plan_requires_explicit_mode_and_matching_archive(command, tmp_path, monkeypatch):
    replay = command('replay_sequence')
    report = tmp_path/'panel/full/result.json'
    report.parent.mkdir(parents=True)
    report.write_text('{}')
    plan = dict(task='panel', planned=False, input_report_sha256='stale',
                intervals=[dict(index=1),dict(index=1)])
    path = tmp_path/'planning.json'
    path.write_text(json.dumps(plan))
    out = tmp_path/'out'
    with pytest.raises(ValueError, match='partial'):
        replay.replay(tmp_path, tmp_path, out)
    with pytest.raises(ValueError, match='Archive'):
        replay.replay(tmp_path, tmp_path, out, substitute=True)
    assert not out.exists()
    plan['input_report_sha256'] = hashlib.sha256(report.read_bytes()).hexdigest()
    path.write_text(json.dumps(plan))
    from types import SimpleNamespace
    monkeypatch.setattr(replay,'load_recorded_plan',lambda *args,**kwargs:
                        (SimpleNamespace(directory=tmp_path),[1,2,3],[],[],{}))
    with pytest.raises(ValueError, match='duplicate'):
        replay.replay(tmp_path, tmp_path, out, substitute=True)


def test_unmatched_rejected_trial_still_checks_initial_vector(command, tmp_path):
    audit = command('audit_restricted_trials')
    row = dict(index=4, steps=16, nx=100, ng=120, passed=False, initial_sha256='a',
               endpoints_sha256='e', error='numerical rejection')
    plan = dict(task='panel', policy='transcribe', budget=30., backend='ci-ddp',
                keyframes=9, seed='smooth', input_report_sha256='report', intervals=[row])
    folders = [tmp_path/'a', tmp_path/'b']
    for folder in folders:
        folder.mkdir()
        row['initial_sha256'] = folder.name
        (folder/'planning.json').write_text(json.dumps(plan))
    result = audit.compare(folders[:1])
    assert result['trials'][0]['execution_passed'] is None
    with pytest.raises(ValueError, match='initial_sha256'):
        audit.compare(folders)


@pytest.mark.parametrize('task,support', [('rby','panda'), ('mix','rb5')])
def test_render_matches_replaced_hand_and_rejects_modified_models(command, tmp_path, task, support):
    from contact_transfer.transfer_lift import setup
    render = command('render_recording')
    config = json.loads(Path('configs/transfer-lift.json').read_text())
    p = setup(tmp_path, support, dict(config, shared_tool=True))
    specs, _, _ = render.layout(task)
    scene = tmp_path/'scene.xml'
    scene.write_text('<mujoco/>')
    meta = dict(scene_sha256=render.digest(scene),
                support_tools=[p.case.data[k] for k in ('mobile_support_tool','external_support_tool')])
    src = tmp_path/'execution.npz'
    models = render.measured_support_models(src, specs, meta)
    assert len(models) == 2
    assert specs[0]['joint_names'] == list(p.case.rby.joint_names)
    assert specs[1]['joint_names'] == list(p.case.panda.joint_names)
    assert [i for s in specs for i in s['q_indices']] == list(range(14+p.case.rby.n+p.case.panda.n))
    (tmp_path/'mobile-support.urdf').write_text('<robot/>')
    with pytest.raises(ValueError, match='modified'):
        render.measured_support_models(src, specs, meta)
