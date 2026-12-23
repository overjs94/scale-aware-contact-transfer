import numpy as np
import pytest

from contact_transfer.robotiq import JawRelease


def test_tendon_ramp_is_monotonic_and_rearms():
    ramp = JawRelease(.12)
    theta = .44
    samples = []
    for _ in range(125):
        theta = ramp.step(theta,.001)
        samples.append(theta)
    assert np.all(np.diff(samples)<=0)
    assert .439 < samples[0] < .44
    assert samples[59] == pytest.approx(.22)
    assert samples[119:] == [0.]*6
    ramp.reset()
    assert ramp.step(.26,.06) == pytest.approx(.13)
    assert ramp.step(.13,.07) == 0.
    assert JawRelease(0.).step(.3,.001) == 0.


@pytest.mark.parametrize('value', [-.1, np.inf, np.nan])
def test_invalid_release_time(value):
    with pytest.raises(ValueError):
        JawRelease(value)
    with pytest.raises(ValueError):
        JawRelease(.1).step(.1,value)


def test_release_profile_is_optional():
    from contact_transfer.configuration import configuration_from_dict, load_task_configuration
    old = load_task_configuration('panel')
    assert 'release_duration_s' not in old.to_dict()['execution']
    cfg = load_task_configuration('panel','configs/pmi-scc-release.json')
    assert cfg.execution.release_duration_s == .12
    assert configuration_from_dict(cfg.to_dict()) == cfg
    bad = cfg.to_dict()
    bad['execution']['release_duration_s'] = -1.
    with pytest.raises(ValueError,match='release_duration_s'):
        configuration_from_dict(bad)


def test_ramp_audit_rejects_mismatched_native_references(tmp_path,monkeypatch):
    from pathlib import Path
    import json
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from audit_jaw_release import compare

    def save(name, duration, reference):
        folder = tmp_path/name
        (folder/'native').mkdir(parents=True,exist_ok=True)
        metadata = dict(joint_names=['fixture_driver_joint'], actuator_modes=['position'],
                        reference_id=name,plan_id='test',controller_configuration={'release_duration_s':duration})
        (folder/'result.json').write_text(json.dumps(dict(native=metadata,execution_passed=True,
                                                          effort_limit_events=[])))
        np.savez(folder/'native/execution.npz',metadata_json=json.dumps(metadata),
                 time=[0.,.001,.002],q_reference=reference,q=np.zeros((3,1)),
                 object_pose=np.zeros((3,1,7)),torque=[[1.],[.6 if duration else 2.5]])
        return folder
    a = save('before',0.,[1.,2.,3.])
    b = save('after',.12,[1.,2.,3.])
    assert compare(a,b)['first_effort_difference_s']==.001
    save('after',.12,[1.,2.,4.])
    with pytest.raises(ValueError,match='q_reference'):
        compare(a,b)
