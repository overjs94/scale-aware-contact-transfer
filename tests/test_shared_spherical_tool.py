from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
import numpy as np
from contact_transfer.robot import Robot
from contact_transfer.spherical_tool import mount,specification,canonical_path,archived_tool


def test_three_full_tasks_share_physical_sphere_and_ee_transform(tmp_path):
    source=Path(__file__).parents[1]/'src/contact_transfer/scenarios';records=[]
    for scenario in ['table_assembly','free_articulated','panel_fixture']:
        original=Robot(source/scenario/'point_arm.urdf');robot,spec=mount(original,tmp_path/scenario/'point.urdf')
        records.append(spec);assert robot.joint_names==original.joint_names
        for q in [robot.neutral(),np.array([.1,-.4,.2,-1.5,.1,1.4,.2])]:
            T=np.linalg.inv(robot.fk(q,'panda_link8'))@robot.fk(q,'tip')
            np.testing.assert_allclose(T,specification()['ee_to_tip'],atol=1e-12)
            np.testing.assert_allclose(robot.fk(q,'panda_link8'),original.fk(q,'panda_link8'),atol=1e-12)
        model = robot.symbolic()
        v = np.linspace(-.05, .1, robot.nv)
        for method, args in [('mass', (q,)), ('bias', (q, v)), ('gravity', (q,)),
                             ('inverse_dynamics', (q, v, -v)), ('jacobian', (q, 'tip'))]:
            expected = np.asarray(getattr(robot, method)(*args))
            computed = np.asarray(getattr(model, method)(*args)).reshape(expected.shape)
            np.testing.assert_allclose(computed, expected, atol=2e-8, rtol=2e-8)
    assert len({r['urdf_sha256'] for r in records})==1
    assert records[0]['radius_m']==.025
    np.testing.assert_allclose(np.array(records[0]['ee_to_tip'])[:3,3],[0,0,.065],atol=1e-12)


def test_short_stem_mass_and_collision_follow_geometry():
    link = ET.parse(canonical_path()).find("link[@name='extension']")
    for tag in ('visual', 'collision', 'inertial'):
        np.testing.assert_allclose(np.fromstring(link.find(tag+'/origin').get('xyz'), sep=' '),
                                   [0, 0, .02])
    for tag in ('collision', 'visual'):
        cylinder = link.find(tag+'/geometry/cylinder')
        assert float(cylinder.get('length')) == .04
        assert float(cylinder.get('radius')) == .008
    m = float(link.find('inertial/mass').get('value'))
    assert m == pytest.approx(.05*.04/.14)
    inertia = link.find('inertial/inertia')
    for name in ('ixx', 'iyy'):
        assert float(inertia.get(name)) == pytest.approx(m*(3*.008**2+.04**2)/12)
    assert float(inertia.get('izz')) == pytest.approx(m*.008**2/2)


def test_archive_replay_requires_consistent_tool_identity():
    short, legacy = specification(), specification(archived=True)
    assert legacy['ee_to_tip'][2][3] == pytest.approx(.165)

    def manifest(*profiles):
        return dict(specs=[dict(kind='P', point_tool_profile=s) for s in profiles])

    assert not archived_tool(manifest(short))
    assert archived_tool(manifest(legacy))
    for invalid in [manifest(short, legacy), manifest(dict(urdf_sha256='other'))]:
        with pytest.raises(ValueError):
            archived_tool(invalid)


@pytest.mark.parametrize('case', ['panel', 'box', 'assembly'])
def test_current_recordings_and_physical_scene_use_same_tool(case):
    import hashlib
    import json
    root = Path(__file__).resolve().parents[1]
    study = root/'docs/validation/short-tip'
    audit = json.loads((study/'plans'/case/'audit.json').read_text())
    clip = json.loads((study/f'{case}-trace.json').read_text())
    plan = study/'plans'/case/'full/planning'/audit['candidate']
    manifest = json.loads((plan/'planning-manifest.json').read_text())
    assert audit['passed'] and audit['trace']['plan_id'] == clip['plan_id']
    assert audit['trace']['execution_sha256'] == clip['recording_sha256']
    assert not archived_tool(manifest)
    model = root/'web/models/panda_point_65/robot.urdf'
    prepared = hashlib.sha256(model.read_bytes()).hexdigest()
    points = {s['id'] for s in manifest['specs'] if s['kind'] == 'P'}
    assert points == set(clip['spherical_tools']) and points
    for name in points:
        assert clip['urdfs'][name] == prepared
        assert clip['spherical_tools'][name][0]['tcp_m'] == pytest.approx(.065)
    assert len(audit['intervals']) == len(manifest['keyframes'])-1
    for row in audit['intervals']:
        k = row['index']
        with np.load(plan/f'interval{k}.npz', allow_pickle=False) as data:
            assert len(data['dt']) == row['steps']
            assert json.loads(str(data['metadata_json']))['objective'] == row['objective']
