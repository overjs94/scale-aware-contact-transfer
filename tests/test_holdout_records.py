"""Rebuild published denominators and detect mismatched runs without large raw logs."""
import csv
import json
from pathlib import Path

import pytest


@pytest.fixture
def study(monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    import benchmark_lift_holdout
    return benchmark_lift_holdout


def test_archive_matches_all_paired_runs(study):
    spec=study.read_json(study.ROOT/'protocol.json')
    tables={}
    for stage,n in (('trials',48),('reserved',12)):
        directory=study.ROOT/stage
        rows=tables[stage]=study.verified_rows(study.ROOT,stage,spec)
        assert len(rows)==n and len({r['trace_sha256'] for r in rows})==n
        assert study.summarize(rows)==study.read_json(directory/'summary.json')
        with (directory/'outcomes.csv').open(newline='') as file:
            assert list(csv.DictReader(file))==[
                {k:str(v) if v is not None else '' for k,v in row.items()} for row in rows]
        for row in rows:
            assert row['saturated_samples']==0
            if stage=='reserved':
                assert row['source_margin']=='on'
            if row['condition']=='baseline':
                assert row['missed_during'] is None
            else:
                assert 0<=row['missed_during']<=500 and 0<=row['unforced_same_window']<=500
    assert study.paired_reserve(tables['trials'],tables['reserved'])==study.read_json(
        study.ROOT/'reserved/paired.json')
    with pytest.raises(ValueError,match='Duplicate'):
        study.paired_reserve(tables['trials'],tables['reserved']*2)
    with pytest.raises(ValueError,match='Unmatched'):
        study.paired_reserve([],tables['reserved'])


def test_audit_rejects_modified_pulse_and_geometry(study,monkeypatch):
    spec=study.read_json(study.ROOT/'protocol.json')
    wrong=json.loads(json.dumps(spec))
    wrong['pulses']['early']['direction']=[0.,1.,0.]
    with pytest.raises(ValueError,match='Disturbance mismatch'):
        study.verified_rows(study.ROOT,'trials',wrong)
    reader=study.read_json
    def tampered(path):
        value=reader(path)
        if path.name=='geometry.json':
            value['trace_sha256']='missing'
        return value
    monkeypatch.setattr(study,'read_json',tampered)
    with pytest.raises(ValueError,match='geometric separation'):
        study.verified_rows(study.ROOT,'trials',spec)


@pytest.mark.parametrize('case,n', [('assembly',9),('box',7),('panel',8)])
def test_transfer_uses_all_archived_commands_and_no_grasp_weld(study,case,n):
    run=study.ROOT/'tasks'/case
    audit=study.read_json(run/'audit.json')
    result=study.read_json(run/'result.json')
    original=study.read_json(study.ROOT.parent/'pmi-strict/data'/case/'after/ci-ddp-merit/replay/result.json')
    assert audit['execution_passed']==result['execution_passed']
    assert audit['nominal_passed']==original['execution_passed']
    assert audit['intervals']==n and result['scope']['fresh_indices']==list(range(n))
    assert result['native']==original['native']
    assert result['scope']==dict(original['scope'],dwell_test=audit['dwell'])
    assert audit['dwell']['fraction']==.5 and audit['dwell']['rho']>0
    assert audit['dwell']['direction']==[1.,-2.,1.]
    assert result['passive_objects']==dict(original['passive_objects'],
                                            external_disturbances=audit['dwell']['pulses'])
    assert len(audit['dwell']['pulses'])==(2 if case=='assembly' else 1)
    assert not result['passive_objects']['attachments'] and not result['object_pose_prescribed']
    assert audit['actuator_limit_samples']==sum(e['samples'] for e in result['effort_limit_events'])


def test_mobile_guard_and_drive_are_verified_together(study):
    folder=study.ROOT/'mobile'
    audit=study.read_json(folder/'audit.json')
    report=study.read_json(folder/'report.json')
    drive=study.read_json(folder/'drive.json')
    settings=study.read_json(folder/'planning.json')
    assert report['whole_body']==drive==settings['whole_body']
    assert audit['plan_id']==settings['plan_id']==report['plan_id']
    assert audit['tracking_reserve']==drive['settings']['tracking_reserve']==study.read_json(
        study.ROOT/'reserve.json')
    assert audit['control']==study.read_json(study.ROOT/'protocol.json')['control']
    assert audit['saturated_samples']==sum(report['joint_check']['saturated_samples'])==0
    assert not report['mobile_base_pose_prescribed'] and not report['object_pose_prescribed']
    assert report['execution_passed'] and audit['passed'] and report['all_tools_released']
