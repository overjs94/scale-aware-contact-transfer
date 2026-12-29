"""Independent consistency checks on support-aware physical replays and benchmarks."""

import json
from hashlib import sha256
from itertools import product
from pathlib import Path

import numpy as np
import pytest

VALIDATION = Path(__file__).resolve().parents[1] / "docs/validation"
STUDY = VALIDATION / "pmi-handoff"
MODES = ("on", "off")
METHODS = ("ipopt", "ci-ddp-merit")


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def test_panel_control_and_independent_direction_pairs():
    rows = read(STUDY / "summary.json")
    expected = {("control", "panel", s, m) for s, m in product(METHODS, MODES)}
    expected.update(("novel", task, "ipopt", m) for task, m in product(("panel", "box", "assembly"), MODES))
    assert len(rows) == 10 and {(r["group"], r["task"], r["method"], r["mode"]) for r in rows} == expected
    pulses = {}
    for row in rows:
        task, mode, method = row["task"], row["mode"], row["method"]
        path = STUDY / row["group"] / task / mode / method
        a, r, inp, g, f = [
            read(path / (key + ".json")) for key in ("audit", "result", "input", "contact", "point-loads")
        ]
        assert a["execution_sha256"] == g["execution_sha256"] == f["execution_sha256"]
        assert a["plan_id"] == inp["plan_id"] == g["plan_id"] == r["native"]["plan_id"] == f["plan_id"]
        assert a["execution_passed"] == r["execution_passed"] == row["passed"]
        assert a["actuator_limit_samples"] == row["saturated"]
        assert r["minimum_actuator_margin_Nm"] == row["min_margin_Nm"] == a["min_actuator_margin_Nm"]
        assert r["native"]["controller_configuration"]["torque_integration"] == "pmi_root_eigen"
        assert f["sample_dt_s"] == r["native"]["timestep"] == 0.001
        assert r["contacts_enabled"] and not r["object_equality_constraints_used"]
        assert not r["object_pose_prescribed"] and not r["passive_objects"]["object_actuators"]
        assert r["passive_objects"]["free_object_roots"] == (2 if task == "assembly" else 1)
        settings = r["online_allocation"]["policy"]
        assert settings["allocation_profile"] == "compliant" and settings["allocation_kernel"] == "eigen"
        assert settings["allocation_dt_s"] == 0.01 and settings["disturbance_filter_s"] == 0.03
        decision = a["allocation"]
        assert row["solves"] == decision["solves"] == r["online_allocation"]["total_solves"]
        assert row["rejected"] == decision["rejected"] == row["solves"] - decision["accepted"]
        assert row["corrected"] == decision["corrected_commands"] <= decision["accepted"]
        assert not decision["scheduled_support_updates"]
        assert row["violations"] == sum(v["failed_samples"] for v in f["interfaces"].values())
        for field in ("missing", "pulse_missing"):
            assert row[field] == sum(v[field] for v in g["loaded_contacts"].values())
        assert row["min_contact"] == min(
            v for v in r["maintained_contact_fraction"].values() if v is not None
        )
        for key, source in (("max", "maximum"), ("final", "final")):
            assert row[key + "_position_mm"] == 1000 * max(
                item[source + "_position_error_m"] for item in r["object_tracking"].values()
            )
        base = VALIDATION / "pmi-target/panda"
        for src in (VALIDATION / "pmi-continuity", VALIDATION / "pmi-recovery", base):
            final = src / task / mode / method / "final"
            if (final / "planning.json").is_file():
                break
        plan = read(final / "planning.json")
        assert plan["strict"] and plan["planned"] and plan["backend"] == method
        assert inp["scope"]["interval_sha256"] == {
            str(i): digest(final / f"interval{i}.npz") for i in range(len(plan["intervals"]))
        }
        dwell = a["dwell"]
        assert dwell["direction"] == ([0, 0, -1] if row["group"] == "control" else [2, -1, -3])
        assert dwell["common_radius"] == min(
            read(base / task / m / "keys/keys.json")[0]["rho"] for m in MODES
        )
        assert dwell["fraction"] == 0.5 and dwell["pulses"] == r["passive_objects"]["external_disturbances"]
        assert pulses.setdefault((row["group"], task), dwell["pulses"]) == dwell["pulses"]
        if row["group"] == "control":
            old = VALIDATION / "pmi-response/knot" / mode / method
            oldaudit = read(old / "audit.json")
            assert oldaudit["dwell"] == dwell and oldaudit["plan_id"] == a["plan_id"]
            for field in (
                "initial_pose_sha256",
                "compiled_model_sha256",
                "controller_configuration",
                "timestep",
            ):
                assert read(old / "result.json")["native"][field] == r["native"][field]
            assert (
                decision["full_rank_point_witnesses"] + decision["support_point_witnesses"] == row["solves"]
            )
            assert (
                row["passed"]
                and row["rejected"] == row["saturated"] == row["violations"] == row["pulse_missing"] == 0
            )
            assert decision["max_point_residual"] < 2.0e-5
            data = np.loadtxt(path / "handoff.csv", delimiter=",", skiprows=1)
            assert data.shape == (3561, 5)
            np.testing.assert_allclose(data[:, 0], np.arange(21740, 25301) / 1000)
            for j, k in enumerate(("knot", "compliant")):
                window = row["handoff"][k]
                assert window["peak_edge_N"] == max(data[:, 1 + 2 * j])
                assert window["peak_jig_N"] == max(data[:, 2 + 2 * j])
                assert window["first_jig_s"] == data[data[:, 2 + 2 * j] > 0.1, 0][0]
            assert row["handoff"]["compliant"]["peak_jig_N"] < row["handoff"]["knot"]["peak_jig_N"]


@pytest.mark.parametrize("mode", MODES)
def test_mixed_position_control(mode):
    path = STUDY / "lift" / mode
    source = VALIDATION / "pmi-target"
    a = read(path / "audit.json")
    assert a["plan_sha256"] == digest(source / "plans" / mode / "rb5-ipopt/planning.json")
    assert (
        a["bounds_N"] == read(source / "certificates" / mode / "ipopt.json")["capacity"]["mass"]["bound_N"]
    )
    assert np.all(abs(np.asarray(a["pulse"]["force_world_N"])) < a["bounds_N"])
    assert a["pulse"] == read(STUDY / "lift/on/audit.json")["pulse"]
    old = read(path / "original.json")
    for variant, result in a["results"].items():
        r = read(path / f"{variant}.json")
        for key in (
            "compiled_model_sha256",
            "initial_pose_sha256",
            "plan_id",
            "guard",
            "actuator_modes",
            "plant",
        ):
            assert r[key] == old[key]
        assert r["execution_passed"] == result["passed"] and r["fixed_support_released"]
        assert r["external_disturbances"] == [a["pulse"]] and r["plant"]["density_scale"] == 1.1
        assert r["actuator_modes"][-6:] == ["position"] * 6
        assert result["hits"] == sum(r["joint_check"]["saturated_samples"]) == 0
        assert result["final_position_mm"] == 1000 * r["keyframe_errors_m_rad"][-1][0]
        if variant == "eigen":
            assert result["accepted"] == result["attempts"] == r["online_allocation"]["accepted"] == 600
            assert result["max_balance_error"] < 2.0e-5
        else:
            assert "online_allocation" not in r


def test_kernel_and_callback_benchmarks():
    kernel, loop = [read(STUDY / file) for file in ("kernel.json", "loop.json")]
    a = read(STUDY / "control/panel/off/ipopt/audit.json")
    assert kernel["plan_id"] == loop["plan_id"] == a["plan_id"]
    assert kernel["allocation_sha256"] == a["allocation"]["log_sha256"]
    assert loop["execution_sha256"] == a["execution_sha256"]
    count = kernel["rounds"] * len(range(0, a["allocation"]["solves"], kernel["stride"]))
    for key in ("hard", "compliant"):
        entry = kernel[key]
        assert entry["maximum_accepted_component_difference"] < 2.0e-5
        assert len({v["accepted"] for v in entry["kernels"].values()}) == 1
        for v in entry["kernels"].values():
            assert v["calls"] == count and 0 <= v["over_10ms"] <= v["over_1ms"] <= count
    for group in loop["callbacks"].values():
        assert group["all"]["samples"] == 1750
        assert group["with_solve"]["samples"] == loop["allocation_attempts"] == 175
        assert group["without_solve"]["samples"] == 1575
