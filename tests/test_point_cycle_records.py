"""Check correspondence to the earlier plans, both policies and plotted windows."""

import json
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1] / "docs/validation"
HERE = ROOT / "pmi-cycle"


def read(path):
    return json.loads((HERE / path).read_text())


def test_same_panel_native_inputs_and_bounded_delivery():
    original = read("off-0.json")
    for name in ("off-0", "off-5", "on-5"):
        row = read(name + ".json")
        previous = read("../pmi-envelope/panel/" + row["mode"] + "/ipopt/audit.json")
        assert row["reference_sha256"] == previous["execution_sha256"]
        assert row["plan_id"] == previous["plan_id"]
        for key in ("compiled_model_sha256", "external_disturbances"):
            assert row[key] == previous[key] == original[key]
        assert row["clock_samples"] == 30582 and row["passed"] and row["execution_passed"]
        assert row["task"]["all_tools_released"] and row["task"]["placed_on_jig"]
        assert row["task"]["jig_support_final_N"][2] == pytest.approx(row["task"]["object_weight_N"])
        assert row["minimum_actuator_margin_Nm"] > 0 and not row["effort_limit_events"]
        assert row["accepted"] == row["attempted"]
        for key in row["contacts"]:
            assert row["contacts"][key]["required"] > 0 and row["contacts"][key]["missing"] == 0
            assert row["forces"][key]["failed_samples"] == 0
        if row["lag_steps"]:
            w = row["worker"]
            assert w["submitted"] == row["attempted"] == w["applied"] + w["discarded"]
            assert w["lag_steps"] == row["lag_steps"] == 5 and w["simulation_waits_at_delivery"]
            assert 0 <= w["worker_late"] <= w["submitted"]
        else:
            assert row["worker"] is None and row["control_sha256"] == previous["control_sha256"]
            assert all(x == 0 for x in row["max_absolute_difference"].values())


def test_signed_drive_witnesses_and_real_motion():
    original = read("../pmi-target/mobile/audit.json")
    for sign, name in ((1, "positive"), (-1, "negative")):
        row = read(name + ".json")
        for key in (
            "plan_id",
            "case_id",
            "initial_state_sha256",
            "compiled_model_sha256",
            "control",
            "tracking_reserve",
            "timestep",
            "scene_sha256",
            "engine_version",
            "actuator_modes",
        ):
            assert row[key] == original[key]
        assert row["reference_sha256"] == original["execution_sha256"]
        proof = row["verification"]
        assert proof["max_vertex_residual"] <= 1.0e-7
        assert proof["vertex_checks"] == 2 * proof["cells"] == 512
        assert row["pulse"]["force_world_N"] == [0.0, float(sign), 0.0]
        assert [0.0, 0.0, 0.0, *row["pulse"]["force_world_N"]] in proof["vertices_world"]
        assert row["prefix_ticks"] * row["timestep"] == pytest.approx(row["pulse"]["start"])
        assert row["travel_during_pulse_m"] > 0.08 and row["peak_panel_difference_m"] > 0
        assert row["pulse_contacts_missing"] == [0, 0] and row["saturated_samples"] == 0
        assert row["passed"] and row["released"]


def test_comparison_order_and_budget_accounting():
    runs = read("paired.json")
    modes = [(False, 0), (True, 0), (True, 5)]
    assert len(runs) == 9
    assert [(x["point_cycle"], x["lag_steps"]) for x in runs] == sum(
        [modes[i:] + modes[:i] for i in range(3)], []
    )
    for row in runs:
        lag = row["lag_steps"]
        assert row["plan_id"] == read("off-0.json")["plan_id"]
        if lag:
            assert row["execution_sha256"] == read("off-5.json")["execution_sha256"]
        assert row["allocation_attempts"] == 175 and row["matching_prefix_s"] == 3.75
        for clock, values in row["callbacks"].items():
            assert clock in ("wall", "thread_cpu")
            field = "submission" if lag else "solve"
            assert values["with_" + field]["samples"] == 175
            assert values["without_" + field]["samples"] == 1575
            assert values["all"]["samples"] == 1750
            assert values["all"]["over_budget"] == sum(
                values[k + field]["over_budget"] for k in ("with_", "without_")
            )


def test_plotted_traces():
    t, sync, lag = np.loadtxt(HERE / "support.csv", delimiter=",", skiprows=1).T
    for signal, name in ((sync, "off-0"), (lag, "off-5")):
        assert signal.max() == pytest.approx(read(name + ".json")["peak_support_N"])
    x, p, m = np.loadtxt(HERE / "lateral.csv", delimiter=",", skiprows=1).T
    for clock in (x, t):
        np.testing.assert_allclose(np.diff(clock), 0.001, rtol=0, atol=1.0e-10)
    assert np.all(p[x < 15.75] == 0) and np.all(m[x < 15.75] == 0)
    assert p.max() > 0.5 and m.min() < -0.5
