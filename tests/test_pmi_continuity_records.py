"""Audit the strict recovery and keep the two physical interventions separate."""

import json
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_recording import load_interval, load_key

HERE = Path("docs/validation/pmi-continuity")
OLD = HERE.parent / "pmi-recovery"


def read(path):
    return json.loads(path.read_text())


def test_insertion_same_primal_and_strict_acceptance(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from replay_sequence import check_update

    folder = HERE / "assembly/off/ipopt/final"
    plan = read(folder / "planning.json")
    prior = HERE.parent / "pmi-target/panda/assembly/off"
    before = read(prior / "ipopt/attempts.json")
    assert plan["strict"] and plan["planned"] and plan["initial_max_motion_iterations"] == 240
    assert (plan["tolerance"], plan["independent_tolerance"], plan["acceptance"]) == (1e-6, 2e-5, 2e-6)
    keys = [load_key(prior / f"keys/key{k}.npz", f"assembly/off/{k}") for k in range(10)]
    for k, (initial, r) in enumerate(zip(before, plan["intervals"], strict=True)):
        assert r["index"] == k and r["passed"] and r["independent"]["passed"]
        endpoint = np.stack([keys[k].q, keys[k + 1].q])
        assert (
            r["endpoints_sha256"]
            == initial["endpoints_sha256"]
            == sha256(endpoint.astype("<f8").tobytes()).hexdigest()
        )
        assert r["initial_sha256"] == initial["initial_sha256"]
        file = folder / f"interval{k}.npz"
        assert r["solution_sha256"] == sha256(file.read_bytes()).hexdigest()
        sol = load_interval(file, r["endpoints_sha256"])
        check_update(plan, r, sol)
        np.testing.assert_allclose(sol.q[[0, -1]], endpoint, atol=2e-5, rtol=0)
        assert r["failed_attempts"] == ([] if initial["passed"] else [initial])
    new = plan["intervals"][5]
    d = HERE / "diagnostics"
    default, pilot, on = [
        read(d / f"{s}.json")["intervals"][0] for s in ("off-default", "off-pilot", "on-regularized")
    ]
    assert new["restoration_profile"] == on["restoration_profile"] == "regularized"
    assert not default["passed"] and not on["passed"]
    assert min(max(r["kkt"].values()) for r in (default, on)) > 1e-6
    assert new["arm_restoration"]["limit"] + sum(new["iterations"]) <= 240
    assert new["iterations"] == pilot["iterations"] == [11] and max(new["kkt"].values()) <= 1e-6
    assert pilot["kkt"] == new["kkt"] and new["objective"] == pilot["objective"]
    for row in (default, pilot):
        assert row["arm_restoration"]["seed_sha256"] == new["arm_restoration"]["seed_sha256"]
        for field in ("initial_sha256", "endpoints_sha256", "steps", "nx", "ng", "max_iterations"):
            assert row[field] == new[field]
    with np.load(d / "off-pilot.npz") as a, np.load(folder / "interval5.npz") as b:
        assert set(a.files) == set(b.files)
        for k in set(a.files) - {"metadata_json"}:
            np.testing.assert_array_equal(a[k], b[k])


def test_primary_matrix():
    rows = read(HERE / "summary.json")
    assert len(rows) == 12 and sum(r["certified_intervals"] for r in rows) == 96
    assert len({(r["task"], r["source"], r["backend"]) for r in rows}) == 12
    assert sum(r["rerun"] for r in rows) == 1
    schedules = {}
    for r in rows:
        p = read(HERE / r["plan"])
        outcome = HERE / r["result"]
        result = read(outcome)
        assert p["strict"] and p["planned"] == r["planned"]
        assert r["certified_intervals"] == len(p["intervals"]) == sum(t["passed"] for t in p["intervals"])
        assert r["objective"] == pytest.approx(sum(t["objective"] for t in p["intervals"]))
        assert r["accepted_cpu_s"] == pytest.approx(sum(t["total_cpu_s"] for t in p["intervals"]))
        assert r["charged_cpu_s"] == pytest.approx(p["total_cpu_s"])
        assert r["execution_passed"] == result["execution_passed"]
        assert (
            not result["passive_objects"]["attachments"]
            and not result["passive_objects"]["object_actuators"]
        )
        assert not result["object_pose_prescribed"] and result["native"]["contacts_enabled"]
        assert r["actuator_limit_samples"] == sum(x["samples"] for x in result["effort_limit_events"]) == 0
        assert r["min_actuator_margin_Nm"] == result["minimum_actuator_margin_Nm"] > 0
        pulses = result["scope"]["dwell_test"]["pulses"]
        assert pulses == schedules.setdefault(r["task"], pulses)
        if r["rerun"]:
            a = read(outcome.parent / "audit.json")
            assert a["plan_id"] == result["native"]["plan_id"]
            assert a["execution_sha256"] == read(outcome.parent / "contact.json")["execution_sha256"]


def test_panel_controller_uses_same_plant_and_plan():
    records = read(HERE / "control.json")
    assert [x["gain"] for x in records].count(2) == 4 and len(records) == 5
    old = {
        r["plan_id"]: r["loaded_contacts"]
        for r in read(OLD / "pulse-response.json")
        if r["task"] == "panel"
    }
    for row in records:
        initial = read(HERE / row["original"])
        path = HERE / row["variant"]
        new = read(path)
        for key in (
            "compiled_model_sha256",
            "initial_pose_sha256",
            "engine_version",
            "plan_id",
            "timestep",
        ):
            assert new["native"][key] == initial["native"][key]
        assert new["scope"]["dwell_test"] == initial["scope"]["dwell_test"]
        control = new["native"]["controller_configuration"]
        assert (
            row["gain"] == control["force_k"]
            and row["filter_s"] == control["point_force_filter_s"] == 0.002
        )
        info = read(path.parent / "contact.json")
        assert info["plan_id"] == new["native"]["plan_id"] == row["plan_id"]
        assert info["execution_sha256"] == read(path.parent / "audit.json")["execution_sha256"]
        for pos, raw, result in (
            ("before", old[row["plan_id"]], initial),
            ("after", info["loaded_contacts"], new),
        ):
            assert row[pos]["passed"] == result["execution_passed"]
            assert row[pos]["margin_Nm"] == result["minimum_actuator_margin_Nm"] > 0
            assert row[pos]["missing_total"] == sum(v["missing"] for v in raw.values())
            assert row[pos]["longest_ms"] == max(
                round(1e3 * (b - a)) for v in raw.values() for a, b in v["missing_windows_s"]
            )
            assert {k: r["required"] for k, r in raw.items()} == initial["required_loaded_contact_samples"]


@pytest.mark.parametrize("task", ["panel", "box", "assembly"])
def test_dwell_controls(task):
    a, b = [read(HERE / f"dwell/{task}/{m}.json") for m in ("on", "off")]
    assert a["compiled_model_sha256"] == b["compiled_model_sha256"]
    assert a["common_radius"] == b["common_radius"] == min(a["rho"], b["rho"])
    assert (
        set(a["trials"]) == set(b["trials"]) == {"no_pulse", "original", "+x", "-x", "+y", "-y", "+z", "-z"}
    )
    for d, x in a["trials"].items():
        y = b["trials"][d]
        assert x["direction"] == y["direction"] and x["pulses"] == y["pulses"]
        if d == "no_pulse":
            assert not x["pulses"]
            for t in x, y:
                assert all(
                    v == 0
                    for body in t["response"].values()
                    for window in body.values()
                    for v in window.values()
                )
        else:
            assert x["pulses"]
    for raw in a, b:
        item = next(
            x
            for x in read(HERE / "summary.json")
            if (x["task"], x["source"], x["backend"]) == (task, raw["source"], "ipopt")
        )
        assert raw["plan_sha256"] == sha256((HERE / item["plan"]).read_bytes()).hexdigest()
        run = read(HERE / item["result"])
        assert run["native"]["plan_id"] == raw["plan_id"]
        assert run["native"]["compiled_model_sha256"] == raw["compiled_model_sha256"]
        assert raw["trials"]["original"]["pulses"] == run["scope"]["dwell_test"]["pulses"]


def test_cross_embodiment_reanalysis_links_to_exact_lift_trials():
    root = HERE.parent / "pmi-target"
    original = [r for r in read(root / "summary.json") if r["stage"] == "intermediate"]
    original.extend(
        dict(r, condition="orthogonal") for r in read(root / "orthogonal/summary.json")["trials"]
    )
    traces = {(r["source"], r["solver"], r["condition"]): r for r in original}
    rows = read(HERE / "lift-response.json")
    assert len(rows) == 12
    schedules = {}
    found = set()
    for row in rows:
        source, solver, condition = row["source"], row["solver"], row["condition"]
        found.add((source, solver, condition))
        base = traces[source, solver, "baseline"]
        trial = traces[source, solver, condition]
        assert row["trace_sha256"] == trial["trace_sha256"]
        assert row["no_pulse_sha256"] == base["trace_sha256"]
        assert row["plan_id"] == base["plan_id"] == trial["plan_id"]
        assert trial["continuous_passed"] and base["continuous_passed"]
        assert not trial["saturated_samples"] and not base["saturated_samples"]
        assert row["event"] == schedules.setdefault(condition, row["event"])
        for key in ("pulse", "recovery"):
            assert row[key]["peak_m"] >= row[key]["end_m"] >= 0
            assert row[key]["peak_rad"] >= row[key]["end_rad"] >= 0
    assert len(found) == 12


@pytest.mark.parametrize("mode", ["on", "off"])
def test_dwell_gain_change_holds_every_disturbance_constant(mode):
    baseline = read(HERE / f"dwell/panel/{mode}.json")
    adjusted = read(HERE / f"dwell/panel-k2/{mode}.json")
    assert adjusted["point_control"] == {"point_force_filter_s": 0.002, "force_k": 2.0}
    assert set(adjusted["trials"]) == set(baseline["trials"])
    for k in (
        "plan_id",
        "plan_sha256",
        "compiled_model_sha256",
        "start_s",
        "end_s",
        "stop_s",
        "dt",
        "common_radius",
        "required_loaded_samples",
    ):
        assert baseline[k] == adjusted[k]
    for d, r in adjusted["trials"].items():
        assert r["pulses"] == baseline["trials"][d]["pulses"]
        assert r["min_torque_margin_Nm"] > 0
        assert all(
            0 <= m <= n
            for m, n in zip(r["missing_loaded_samples"], adjusted["required_loaded_samples"], strict=True)
        )


@pytest.mark.parametrize(
    "group,study_dir", [("panel-minus-z", "panel-k2"), ("panel-minus-z-default", "panel")]
)
def test_panel_minus_z_full_sequences_and_pulse_series(group, study_dir):
    folder = HERE / group
    series = np.loadtxt(folder / "poses.csv", delimiter=",", skiprows=1)
    assert series.shape == (1001, 5) and np.isfinite(series).all()
    np.testing.assert_array_equal(series[:, 0], np.arange(1001))
    assert np.max(abs(series[0, 1:])) < 1.0e-9
    for col, mode in enumerate(("on", "off")):
        trial = folder / mode
        result = read(trial / "result.json")
        score = read(trial / "audit.json")
        contacts = read(trial / "contact.json")
        if study_dir == "panel":
            original = read(
                HERE
                / next(
                    r["result"]
                    for r in read(HERE / "summary.json")
                    if (r["task"], r["source"], r["backend"]) == ("panel", mode, "ipopt")
                )
            )
        else:
            original = read(HERE / f"panel/{mode}/ipopt/result.json")
        dwell = read(HERE / f"dwell/{study_dir}/{mode}.json")
        for key in (
            "plan_id",
            "compiled_model_sha256",
            "initial_pose_sha256",
            "engine_version",
        ):
            assert result["native"][key] == original["native"][key]
        controller = result["native"]["controller_configuration"]
        for key, value in original["native"]["controller_configuration"].items():
            assert controller[key] == value
        assert (controller["point_force_filter_s"], controller["force_k"]) == (
            (0.01, 0.25) if study_dir == "panel" else (0.002, 2.0)
        )
        assert score["dwell"]["pulses"] == dwell["trials"]["-z"]["pulses"]
        assert score["execution_sha256"] == contacts["execution_sha256"]
        assert score["execution_passed"] == result["execution_passed"]
        assert score["actuator_limit_samples"] == sum(
            event["samples"] for event in result["effort_limit_events"]
        )
        (p,) = contacts["responses"]
        for j, unit in enumerate(("m", "rad")):
            sampled = series[:501, 1 + 2 * col + j]
            assert sampled.max() == pytest.approx(p["peak_" + unit], abs=1.0e-10)
            assert sampled[-1] == pytest.approx(p["end_" + unit], abs=1.0e-10)
        for (name, r), missed in zip(
            contacts["loaded_contacts"].items(),
            dwell["trials"]["-z"]["missing_loaded_samples"],
            strict=True,
        ):
            ticks = sum(
                round(1000 * max(0, min(b, 3.75) - max(a, 2.75))) for a, b in r["missing_windows_s"]
            )
            assert ticks == missed
            assert 1 - r["missing"] / r["required"] == pytest.approx(
                result["maintained_contact_fraction"][name]
            )
