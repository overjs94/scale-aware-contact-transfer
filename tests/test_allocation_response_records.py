"""Pair each physical run to the frozen plan and check the archived separation proof."""

import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np
import pytest

REPORT = Path(__file__).resolve().parents[1] / "docs/validation/pmi-response"
BASE = REPORT.parent / "pmi-target/panda/panel"
MODES = ("on", "off")
METHODS = ("ipopt", "ci-ddp-merit")
PROFILES = ("planned", "knot", "tracking")


def read(path):
    return json.loads(path.read_text())


def test_matching_and_results():
    rows = read(REPORT / "summary.json")
    assert len(rows) == 12 and {(r["profile"], r["mode"], r["solver"]) for r in rows} == set(
        product(PROFILES, MODES, METHODS)
    )
    paired = {}
    pulses = []
    for row in rows:
        profile, mode, solver = row["profile"], row["mode"], row["solver"]
        folder = REPORT / row["source"]
        result = read(folder / "result.json")
        audit = read(folder / "audit.json")
        inp = read(folder / "input.json")
        diag = read(REPORT / profile / mode / solver / "point-loads.json")
        contact = read(folder / "contact.json")
        assert inp["task"] == "panel" and inp["backend"] == solver
        assert (
            audit["plan_id"]
            == diag["plan_id"]
            == inp["plan_id"]
            == contact["plan_id"]
            == result["native"]["plan_id"]
        )
        assert audit["execution_sha256"] == diag["execution_sha256"] == contact["execution_sha256"]
        assert diag["sample_dt_s"] == result["native"]["timestep"] == 0.001
        assert audit["duration_s"] == result["duration_s"] == 30.581
        assert (
            audit["execution_passed"]
            == result["execution_passed"]
            == row["execution_passed"]
            == (profile != "planned")
        )
        assert result["task_passed"] and result["contacts_enabled"]
        assert (
            result["passive_objects"]["object_actuators"] == result["object_equality_constraints_used"] == 0
        )
        assert not result["object_pose_prescribed"] and not result["passive_objects"]["attachments"]
        assert audit["actuator_limit_samples"] == row["actuator_limit_samples"] == 0
        assert (
            audit["min_actuator_margin_Nm"]
            == row["min_actuator_margin_Nm"]
            == result["minimum_actuator_margin_Nm"]
            > 0
        )
        assert (
            audit["minimum_contact_fraction"]
            == row["minimum_contact_fraction"]
            == min(result["maintained_contact_fraction"].values())
        )
        loads = list(contact["loaded_contacts"].values())
        assert len(loads) == 3 and all(x["pulse_required"] == 500 for x in loads)
        assert row["missing"] == sum(x["missing"] for x in loads)
        assert row["pulse_missing"] == sum(x["pulse_missing"] for x in loads)
        assert row["point_violations_1ms"] == sum(v["failed_samples"] for v in diag["interfaces"].values())
        assert all(v["samples"] == 22901 for v in diag["interfaces"].values())
        if profile != "planned":
            assert row["pulse_missing"] == 0 and row["point_violations_1ms"] == int(profile == "tracking")
            assert result["sampled_interface_wrench_capability"]["passed"]
            policy = result["online_allocation"]["policy"]
            assert policy["allocation_dt_s"] == 0.01 and policy["disturbance_filter_s"] == 0.03
            assert policy.get("allocation_profile", "knot") == profile
            assert policy.get("point_friction_fraction", 1.0) == (0.9 if profile == "tracking" else 1.0)
            alloc = audit["allocation"]
            assert alloc["solves"] == row["solves"] == result["online_allocation"]["total_solves"]
            assert (
                alloc["accepted"] == alloc["full_rank_point_witnesses"] == alloc["solves"] - row["rejected"]
            )
            assert alloc["max_point_residual"] < 2e-5 and alloc["min_point_friction_slack_N"] >= -2e-5
            assert alloc["scheduled_support_updates"] == row["scheduled_support_updates"]
            if profile == "tracking":
                assert (
                    row["rejected"] == 0
                    and row["solves"] == 1978
                    and row["scheduled_support_updates"] == 881
                )
                assert diag["interfaces"]["edge_grip"]["first_failure_s"] == 21.799
        else:
            assert not result.get("online_allocation") and "allocation" not in audit
        for metric in ("maximum", "final"):
            name = "peak" if metric == "maximum" else metric
            assert (
                row[name + "_position_mm"]
                == result["object_tracking"]["panel"][metric + "_position_error_m"] * 1000
            )
        dwell = audit["dwell"]
        assert dwell["direction"] == [0, 0, -1] and dwell["fraction"] == 0.5
        assert dwell["pulses"] == result["passive_objects"]["external_disturbances"]
        (pulse,) = dwell["pulses"]
        assert np.linalg.norm(pulse["force_world_N"]) == pytest.approx(0.5 * dwell["common_radius"])
        pulses.append(pulse)
        native = result["native"]
        control = native["controller_configuration"]
        assert control["torque_integration"] == "pmi_root_eigen" and control["force_k"] == 0.25
        pair = (
            inp["scope"]["interval_sha256"],
            *[
                native[k]
                for k in (
                    "controller_configuration",
                    "compiled_model_sha256",
                    "scene_sha256",
                    "initial_pose_sha256",
                    "plan_id",
                    "engine_version",
                )
            ],
        )
        assert paired.setdefault((mode, solver), pair) == pair
    assert all(p == pulses[0] for p in pulses)
    for (mode, solver), (hashes, *_) in paired.items():
        plan = BASE / mode / solver / "final"
        if mode == "off" and solver == "ipopt":
            plan = REPORT.parent / "pmi-recovery/panel/off/ipopt/final"
        files = sorted(plan.glob("interval*.npz"))
        assert files and hashes == {
            f.stem.removeprefix("interval"): hashlib.sha256(f.read_bytes()).hexdigest() for f in files
        }


@pytest.mark.parametrize("mode,solver", list(product(MODES, METHODS)))
def test_conic_separation_from_archived_keyframes(mode, solver):
    folder = REPORT / "knot" / mode / solver
    a = read(folder / "audit.json")
    with np.load(folder / "rejections.npz", allow_pickle=False) as data:
        assert str(data["log_sha256"]) == a["allocation"]["log_sha256"]
        assert str(data["plan_id"]) == a["plan_id"]
        y, b = data["witness"], data["rhs"]
        assert y.shape == b.shape == (a["allocation"]["rejected"], 6)
        assert np.all(data["status"] == "PrimalInfeasible") and data["active"].all()
        assert np.all(data["mu"] == 0.8)
        assert data["time"][0] == a["allocation"]["first_rejection_s"]
        np.testing.assert_allclose(np.diff(data["time"]), 0.01, atol=1e-9)
        assert np.all(np.sum(y * b, axis=1) < -2e-5 * np.linalg.norm(y, ord=1, axis=1))
        for i in np.unique(data["phase"]):
            with np.load(BASE / mode / f"keys/key{i}.npz", allow_pickle=False) as key:
                w = y[data["phase"] == i]
                velocity = w[:, None, 3:] + np.cross(w[:, None, :3], key["positions"])
                local = np.einsum("kij,nki->nkj", key["rotations"], velocity)
                assert np.all(local[:, :, 2] > 0.8 * np.linalg.norm(local[:, :, :2], axis=2) + 1.0e-9)


def test_plotted_transfer_matches_raw_diagnostics():
    t, edge, jig, other, support = np.loadtxt(REPORT / "handoff.csv", delimiter=",", skiprows=1).T
    assert len(t) == 321 and np.allclose(np.diff(t), 0.001)
    assert t[jig > 0.1][0] == 21.876 and np.max(edge) < 40.0
    diag = read(REPORT / "tracking/on/ipopt/point-loads.json")["interfaces"]["edge_grip"]
    assert t[support > 0.1][0] == t[other.argmax()] == diag["first_failure_s"]
    assert other.max() - 40 == pytest.approx(diag["maximum_residual"])
