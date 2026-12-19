"""Independent controls for the discrete master, physical object and numerical scaling."""

from dataclasses import replace
from itertools import product
from types import SimpleNamespace as Record
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from contact_transfer import full_pipeline as pipeline
from contact_transfer.configuration import TaskConfiguration
from contact_transfer.full_scenario import FullTask
from contact_transfer.grouped_source import equilibrium_row_scale
from contact_transfer.sequence import SEARCH_METHODS, choose_sequence
from tools.build_clamshell import generate, verify_snapshot


def test_discrete_search_matches_enumeration_with_local_rejections():
    rng = np.random.default_rng(81)
    alternatives = [("P", "G")] * 2
    sequences = [((0, 1),) * 4, ((1, 0),) * 4]
    for _ in range(25):
        costs = {
            (t, s[0]): (rng.integers(-9, 6, 4), rng.integers(0, 10, 3))
            for t, s in product(product(*alternatives), sequences)
        }

        def key(k, t, a, previous):
            if (t, a) == (("G", "G"), (0, 1)) and k == 1:
                raise RuntimeError("IK rejected")
            return Record(objective=costs[t, a][0][k])

        def transition(k, l, r, t, seq):
            return Record(
                full_geometry_checked=(t, seq[0]) != (("P", "P"), (1, 0)),
                objective=costs[t, seq[0]][1][k],
            )

        scored = []
        for i, ((t, a), (kc, tc)) in enumerate(costs.items()):
            if (t, a) not in [(("G", "G"), (0, 1)), (("P", "P"), (1, 0))]:
                scored.append((sum(kc) + 0.5 * sum(tc), i, t, a))
        objective, _, types, assignment = min(scored)
        for method in SEARCH_METHODS:
            result = choose_sequence(
                alternatives,
                sequences,
                key,
                transition,
                transition_weight=0.5,
                search=method,
                transition_cost_lower_bound=0.0,
            )
            assert result.best.types == types and result.best.assignments[0] == assignment
            assert result.best.objective == objective
            assert len(result.candidates) + len(result.failures) + len(result.pruned) == 8
            assert all(p["sequence_cost_lower_bound"] > p["incumbent_objective"] for p in result.pruned)
            if method == "exhaustive":
                assert not result.pruned and len(result.failures) == 2


def test_partial_bound_and_tie_order():
    def transition(k, l, r, t, seq):
        return Record(full_geometry_checked=True, objective={"P": 0, "G": 3}[t[0]] if k == 0 else 0)

    def run(value):
        return choose_sequence(
            [("P", "G")],
            [((0,),) * 3],
            lambda k, t, *_: Record(objective=value if t == ("P",) and k == 0 else 0),
            transition,
            search="best_bound",
            transition_cost_lower_bound=0,
        )

    assert run(3).best.types == ("P",)
    assert run(0).pruned[0]["completed_intervals"] == 1
    with pytest.raises(ValueError, match="violates"):
        choose_sequence(
            [("P",)],
            [((0,),) * 2],
            lambda *_: Record(objective=1),
            transition,
            transition_cost_lower_bound=1,
        )
    with pytest.raises(ValueError, match="injective"):
        choose_sequence([("P",), ("G",)], [((0, 0),)], None, None)


def test_preflight_failure_never_becomes_a_valid_cache_hit(tmp_path, monkeypatch):
    planner = object.__new__(pipeline.FullPlanner)
    vars(planner).update(
        task=None,
        directory=tmp_path,
        problems={},
        identities={},
        scenes={},
        steps=16,
        refine_source=True,
        source_settings=None,
        conic_settings=None,
        settings=None,
    )
    monkeypatch.setattr(pipeline.FullProblem, "create", lambda *a, **kw: Record())
    for name in ("fingerprint", "planning_manifest", "build_scene", "write_json"):
        monkeypatch.setattr(pipeline, name, lambda *a, **kw: None)

    def reject(p):
        raise RuntimeError("unreachable")

    planner.preflight = reject
    for _ in range(2):
        with pytest.raises(RuntimeError, match="unreachable"):
            planner.problem(("P",), (0,))
    assert not (planner.problems or planner.identities or planner.scenes)


def test_equilibrium_normalization_does_not_modify_physical_load():
    d = Record(
        nominal=np.array([0.0, -1e-19, 0.03, 1.0]),
        E=np.eye(4),
        D=np.array([[0.001], [0.0], [0.0], [0.0]]),
    )
    np.testing.assert_array_equal(equilibrium_row_scale(d), [0.001, 0.001, 0.03, 1.0])
    assert d.nominal[1] == -1e-19
    d.nominal *= 0
    d.D *= 0
    np.testing.assert_array_equal(equilibrium_row_scale(d), np.ones(4))
    d.nominal[1] = np.nan
    with pytest.raises(ValueError):
        equilibrium_row_scale(d)


def test_clamshell_reproducible_closed_and_open(tmp_path):
    generate(tmp_path)
    verify_snapshot(tmp_path)
    t = FullTask.load("box", tmp_path / "task", configuration="configs/clamshell.json")
    assert t.object.floating_base
    assert t.object.path.name == "clamshell.urdf"
    links = ET.parse(t.object.path).findall("link")
    for link in links:
        bodies = []
        for kind in ["visual", "collision"]:
            elems = link.findall(kind)
            bodies.append(
                [(a.find("origin").get("xyz"), a.find("geometry/box").get("size")) for a in elems]
            )
        assert bodies[0] == bodies[1]
        solids = [(np.fromstring(c, sep=" "), np.fromstring(d, sep=" ") / 2) for c, d in bodies[0]]
        bounds = np.array([[c - d, c + d] for c, d in solids[:5]])
        assert np.max(bounds[:, 1, 2]) - np.min(bounds[:, 0, 2]) == pytest.approx(0.1)
        for i, (c, h) in enumerate(solids):
            for u, v in solids[i + 1 :]:
                assert np.any(abs(u - c) >= h + v - 1e-12)
        if link.get("name") == "moving":
            # Hinge is the origin. Every lid vertex stays above the lower rim.
            for a in np.linspace(0, np.pi / 3, 41):
                for c, h in solids:
                    assert (c[0] - h[0]) * np.sin(a) + (c[2] - h[2]) * np.cos(a) >= -1e-10
    assert len(t.keyframes) == 8
    assert max(k["object_q"][-1] for k in t.keyframes) == pytest.approx(np.pi / 3, abs=1e-5)


def test_contact_policy_can_only_narrow_realizable_hardware(tmp_path):
    with pytest.raises(ValueError):
        TaskConfiguration(allowed_contact_types={"bad": ["P", "P"]})
    t = FullTask.load("box", tmp_path, configuration="configs/clamshell.json")
    f = next(f for f in t.features if len(f.allowed_types) > 1)
    variant = replace(t, configuration=replace(t.configuration, allowed_contact_types={f.id: ["P"]}))
    assert next(v.allowed_types for v in variant.features if v.id == f.id) == ("P",)
    assert len(f.allowed_types) == 2
    with pytest.raises(ValueError, match="Unknown contact"):
        replace(t, configuration=replace(t.configuration, allowed_contact_types={"missing": ["P"]}))
    single = next(f for f in t.features if len(f.allowed_types) == 1)
    with pytest.raises(ValueError, match="compatible physical"):
        replace(
            t, configuration=replace(t.configuration, allowed_contact_types={single.id: ["P", "G"]})
        )


def test_fixed_identity_does_not_inherit_competitors_or_timing():
    winner = dict(types=("G", "P"), assignment=(1, 0), objective=-5, transition_costs=[0.3])
    full = dict(
        selected_types=winner["types"],
        selected_assignment=winner["assignment"],
        accepted_candidates=[winner, dict(types=("P", "P"), assignment=(0, 1))],
        candidate_count=4,
        rejections=[{}],
        pruned_candidates=[{}],
        planning_wall_time_s=45.0,
        allowed_contact_types={"a": ["P", "G"], "b": ["P"]},
    )
    fixed = pipeline.fixed_identity_report(full)
    assert full["candidate_count"] == 4 and len(full["accepted_candidates"]) == 2
    assert not fixed["selection_executed"] and fixed["candidate_count"] == 1
    assert not fixed["rejections"] and not fixed["pruned_candidates"]
    assert fixed["accepted_candidates"] == [winner]
    assert fixed["allowed_contact_types"] == {"a": ["G"], "b": ["P"]}
    assert not fixed["solver_timing_comparison_valid"] and fixed["planning_wall_time_s"] is None


def test_target_profile_does_not_change_motion_or_source():
    from contact_transfer.optimization import SolverSettings

    original = pipeline.scenario_solver_settings()
    profile = replace(original, target_profile="expand-spral")
    target = profile.for_target()
    assert target.options["expand"] and target.options["ipopt.linear_solver"] == "spral"
    assert not profile.options["expand"] and "ipopt.linear_solver" not in original.options
    assert profile.options == original.options and target.options is not profile.options
    assert "ipopt.linear_solver" not in pipeline.source_solver_settings().options
    with pytest.raises(ValueError, match="require IPOPT"):
        SolverSettings(backend="sqp-proxqp", target_profile="expand-spral")
    with pytest.raises(ValueError, match="target_profile"):
        SolverSettings(target_profile="invalid")


def test_native_motor_ablation_is_identical_input_and_passive():
    import hashlib
    import json
    from pathlib import Path

    folder = Path("docs/validation/four-stages/native-ablation")
    r = json.loads((folder / "comparison.json").read_text())
    with np.load(folder / "inputs.npz", allow_pickle=False) as inputs:
        u = inputs["commands"]
        assert len(u) == round(r["duration_s"] / r["dt_s"])
        assert list(u.shape) == r["command_shape"]
        assert hashlib.sha256(u.tobytes()).hexdigest() == r["command_sha256"]
        assert set(inputs["actuator_modes"]) >= {"torque", "position"}
    assert r["original_pose_max_difference"] < 1e-7
    for side in ["on", "off"]:
        audit = r[side]["passive_body_audit"]
        assert audit["object_equality_constraints_used"] == audit["object_actuators"] == 0
    assert min(r["on"]["loaded_steps"].values()) > 0 and not any(r["off"]["loaded_steps"].values())
    assert abs(r["on"]["drop_m"]) < 0.001
    assert r["off"]["drop_m"] == pytest.approx(0.5 * 9.81 * r["duration_s"] ** 2, abs=0.002)


def test_deposited_evaluation_matches_independent_records(monkeypatch):
    from pathlib import Path
    import json

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    import publish_four_stages as study

    d = study.compile_results()
    assert d == json.loads((study.WEB / "report.json").read_text())
    for row in d["runs"]:
        assert row["count"] == row["rejected"] + row["pruned"] + row["complete"]
    for name in ("box", "panel"):
        full = study.EVIDENCE / "plans" / name / "full"
        selection = study.load(full / "result.json")["selection"]
        assert selection["equation_contract"]["full_framework_stage_execution"]
        prefix = (
            "".join(selection["selected_types"])
            + "_"
            + "".join(map(str, selection["selected_assignment"]))
        )
        path = full / "planning" / prefix
        for kind, count in [("key", selection["keyframes"]), ("interval", selection["intervals"])]:
            for i in range(count):
                assert study.load(path / f"{kind}{i}-validation.json")["independent"]["passed"]
    searches = d["search"]["searches"]
    ref = searches["exhaustive"]
    assert len(ref["accepted_candidates"]) == 2
    for trial in searches.values():
        assert trial["selected_types"] == ref["selected_types"]
        assert trial["selected_assignment"] == ref["selected_assignment"]
        assert trial["objective"] == pytest.approx(ref["objective"], abs=1e-8)
        for candidate in trial["accepted_candidates"]:
            assert sum(candidate["keyframe_costs"]) + sum(
                candidate["transition_costs"]
            ) == pytest.approx(candidate["objective"])
    for rows in d["capacity"].values():
        for case in rows:
            assert case["clarabel_passed"] == case["scs_passed"]
            if case["clarabel_passed"]:
                assert case["clarabel"] == pytest.approx(case["scs"], abs=1e-5)


def test_snapshot_only_allows_roundoff_in_inertial_terms(tmp_path):
    generate(tmp_path)
    path = tmp_path / "free_articulated/clamshell.urdf"
    tree = ET.parse(path)
    origin = tree.find("link/inertial/origin")
    coordinates = origin.get("xyz").split()
    coordinates[1] = "0"
    origin.set("xyz", " ".join(coordinates))
    tree.write(path, encoding="utf-8", xml_declaration=True)
    verify_snapshot(tmp_path)
    coordinates[1] = "1e-9"
    origin.set("xyz", " ".join(coordinates))
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(ValueError, match="inertial field"):
        verify_snapshot(tmp_path)
    generate(tmp_path)
    tree = ET.parse(path)
    tree.find("link/collision/geometry/box").set("size", "0.5 0.32 0.017")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(ValueError, match="geometry"):
        verify_snapshot(tmp_path)
