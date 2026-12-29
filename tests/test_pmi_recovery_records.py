"""Reconcile the published retries with the original failed plans."""

import json
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from contact_transfer.full_recording import load_interval, load_key

STUDY = Path("docs/validation/pmi-recovery")
BASE = STUDY.parent / "pmi-target/panda"


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize("task,k", [("box", 4), ("assembly", 5)])
def test_endpoint_isolation(task, k):
    folder = STUDY / "endpoint-control" / task
    original = read(folder / "initial.json")
    assert original["reference"]["independent"]["passed"]
    assert not original["current"]["independent"]["passed"]
    assert original["current"]["max_object_q_change"] < 1e-9
    assert original["current"]["max_arm_q_change_rad"] > 1.0e-3

    def row(name):
        trial = read(folder / (name + ".json"))
        assert trial["strict"] and trial["tolerance"] == 1e-6
        assert trial["task"] == task and trial["backend"] == "ipopt"
        (item,) = trial["intervals"]
        assert item["index"] == k
        return item

    ref = row("reference-direct")
    now = read(BASE / task / "on/ipopt/attempts.json")[k]
    assert ref["passed"] and not now["passed"]
    assert ref["endpoints_sha256"] != now["endpoints_sha256"]
    for direct, staged in [(ref, row("reference-staged")), (now, row("current-staged"))]:
        for key in ["initial_sha256", "endpoints_sha256", "steps", "nx", "ng", "max_iterations"]:
            assert direct[key] == staged[key]
        assert "ipopt_predictor" not in direct
        assert staged["ipopt_predictor"]["limit"] == 30


def test_complete_recoveries_preserve_source_gates_and_cost(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from collect_pmi_sequence import TIMERS
    from replay_sequence import check_update

    found = set()
    pulses = {}
    for path in sorted(STUDY.glob("*/*/*/final/planning.json")):
        task, mode, solver = path.parts[-5:-2]
        found.add((task, mode, solver))
        original = read(BASE / task / mode / solver / "attempts.json")
        plan = read(path)
        assert plan["planned"] and plan["strict"] and plan["backend"] == solver
        assert plan["task"] == task and plan["tolerance"] == 1.0e-6
        assert plan["independent_tolerance"] == 2.0e-5 and plan["acceptance"] == 2.0e-6
        assert plan["initial_max_motion_iterations"] == 240
        rows = plan["intervals"]
        assert plan["objective"] == pytest.approx(sum(r["objective"] for r in rows))
        assert any(not r["passed"] for r in original)
        keys = [
            load_key(BASE / task / mode / f"keys/key{k}.npz", f"{task}/{mode}/{k}")
            for k in range(len(rows) + 1)
        ]
        for k, (before, after) in enumerate(zip(original, rows, strict=True)):
            assert after["index"] == k and after["passed"] and after["independent"]["passed"]
            assert after["initial_sha256"] == before["initial_sha256"]
            endpoint = np.stack([keys[k].q, keys[k + 1].q])
            digest = sha256(endpoint.astype("<f8").tobytes()).hexdigest()
            assert before["endpoints_sha256"] == after["endpoints_sha256"] == digest
            file = path.parent / f"interval{k}.npz"
            assert sha256(file.read_bytes()).hexdigest() == after["solution_sha256"]
            result = load_interval(file, digest)
            check_update(plan, after, result)
            np.testing.assert_allclose(endpoint, result.q[[0, -1]], atol=2e-5, rtol=0.0)
            assert result.objective == after["objective"]
            assert result.continuation["motion_iterations"] == after["iterations"]
            if before["passed"]:
                assert not after["failed_attempts"]
                assert all(after[key] == value for key, value in before.items())
            else:
                assert before == after["failed_attempts"][0]
                assert all(not r["passed"] for r in after["failed_attempts"])
                assert after["max_iterations"] == 240
                assert sum(after["iterations"]) <= 240
                if "ipopt_predictor" in after:
                    assert max(after["kkt"].values()) <= 1e-6
                    if solver == "ci-ddp-merit":
                        assert after["predictor_transfer"] == "primal_dual" and after["iterations"][1] > 0
        for timer in TIMERS:
            cost = sum(r[timer] for r in rows)
            assert plan["accepted_times"][timer] == pytest.approx(cost)
            assert plan[timer] == pytest.approx(
                cost + sum(a[timer] for r in rows for a in r["failed_attempts"])
            )
        score = read(path.parent.parent / "audit.json")
        run = read(path.parent.parent / "result.json")
        assert score["execution_passed"] == run["execution_passed"]
        assert run["scope"]["full_reoptimization"] and not run["scope"]["archived_indices"]
        assert run["native"]["plan_id"] == score["plan_id"]
        assert run["native"]["timestep"] == 0.001 and run["native"]["contacts_enabled"]
        assert score["min_actuator_margin_Nm"] == run["minimum_actuator_margin_Nm"]
        assert not run["passive_objects"]["object_pose_prescribed"]
        assert not run["passive_objects"]["attachments"]
        assert not run["passive_objects"]["object_actuators"]
        disturbance = score["dwell"]["pulses"]
        assert disturbance and disturbance == pulses.setdefault(task, disturbance)
        assert disturbance == run["scope"]["dwell_test"]["pulses"]
    assert {("box", "off", "ipopt"), ("box", "on", "ipopt"), ("panel", "off", "ipopt")} <= found


def test_integrated_barrier_reproduces_replayed_trial(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from replay_sequence import check_update

    (profile,) = read(STUDY / "profiles.json")
    folder = STUDY / "assembly/off/ci-ddp-merit/final"
    assert profile["restoration_profile"] == "low"
    assert profile["initial_barrier"] == 1e-9 and profile["narrow_barrier_floor"] == 1e-12
    pilot = read(folder / "planning.json")["intervals"][5]
    rerun = read(STUDY / profile["verification"])
    (row,) = rerun["intervals"]
    path = STUDY / profile["verification_solution"]
    assert row["restoration_profile"] == "low" and row["passed"] and row["independent"]["passed"]
    assert sha256(path.read_bytes()).hexdigest() == profile["verification_sha256"]
    assert pilot["solution_sha256"] == profile["solution_sha256"]
    assert row["arm_restoration"]["seed_sha256"] == pilot["arm_restoration"]["seed_sha256"]
    for key in ("index", "initial_sha256", "endpoints_sha256", "objective", "kkt", "iterations"):
        assert row[key] == pilot[key]
    check_update(rerun, row, load_interval(path, row["endpoints_sha256"]))
    with np.load(path) as verified, np.load(folder / "interval5.npz") as replayed:
        assert verified.files == replayed.files
        for name in set(verified.files) - {"metadata_json"}:
            assert np.array_equal(verified[name], replayed[name])


def test_summary_counts_failed_plans_and_pairs_the_pulses(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from replay_sequence import check_update

    rows = read(STUDY / "summary.json")
    assert len(rows) == len({(r["task"], r["source"], r["backend"]) for r in rows}) == 12
    assert sum(r["intervals"] for r in rows) == 96
    assert sum(r["certified_intervals"] for r in rows) == 95
    assert sum(r["planned"] for r in rows) == 11
    pulses = {}
    for row in rows:
        task, mode, backend = (row[k] for k in ("task", "source", "backend"))
        source = BASE / task / mode / backend
        initial = (
            read(source / "attempts.json")
            if row["initial_failed"]
            else read(source / "final/planning.json")["intervals"]
        )
        assert row["initial_failed"] == [r["index"] for r in initial if not r["passed"]]
        assert len(initial) == row["intervals"] == row["certified_intervals"] + len(row["failed_indices"])
        if not row["planned"]:
            assert (task, mode, backend) == ("assembly", "off", "ipopt")
            assert row["failed_indices"] == [5] and row["execution_passed"] is row["objective"] is None
            stages = [read(STUDY / name) for name in row["attempts"]]
            ok, failed = [s["intervals"][0] for s in stages]
            assert ok["passed"] and ok["independent"]["passed"] and not failed["passed"]
            assert failed["kkt"]["complementarity"] > stages[1]["tolerance"]
            for attempt in (ok, failed):
                for field in ("endpoints_sha256", "initial_sha256"):
                    assert attempt[field] == initial[attempt["index"]][field]
            sol = load_interval(STUDY / "diagnostics/interval4.npz", ok["endpoints_sha256"])
            check_update(stages[0], ok, sol)
            assert row["charged_cpu_s"] == pytest.approx(
                sum(r["total_cpu_s"] for r in initial + [ok, failed])
            )
            continue
        plan = read(STUDY / row["plan"])
        audit = read((STUDY / row["result"]).parent / "audit.json")
        assert plan["planned"] and all(r["passed"] for r in plan["intervals"])
        assert row["charged_cpu_s"] == plan["total_cpu_s"] and row["objective"] == plan["objective"]
        assert row["accepted_cpu_s"] == plan["accepted_times"]["total_cpu_s"]
        assert row["hybrid"] == any("predictor_transfer" in r for r in plan["intervals"])
        assert audit["dwell"]["pulses"] == row["pulses"] == pulses.setdefault(task, row["pulses"])
        radius = min(read(BASE / task / m / "keys/keys.json")[0]["rho"] for m in ("on", "off"))
        assert radius == row["common_radius"] == audit["dwell"]["common_radius"]
        assert len(row["pulses"]) == (2 if task == "assembly" else 1)
        weights = [0.8, 0.2] if task == "assembly" else [1.0]
        assert audit["dwell"]["fraction"] == 0.5
        for pulse, weight in zip(row["pulses"], weights, strict=True):
            assert pulse["profile"] == "sin_squared" and pulse["duration"] == 0.5
            assert np.linalg.norm(pulse["force_world_N"]) == pytest.approx(weight * 0.5 * radius)
        for metric in (
            "execution_passed",
            "actuator_limit_samples",
            "minimum_contact_fraction",
            "min_actuator_margin_Nm",
        ):
            assert row[metric] == audit[metric]


def test_native_response_records_cover_all_forced_bodies():
    responses = read(STUDY / "pulse-response.json")
    runs = {(r["task"], r["source"], r["backend"]): r for r in responses}
    assert len(runs) == len(responses) == 11
    for row in read(STUDY / "summary.json"):
        k = row["task"], row["source"], row["backend"]
        if not row["planned"]:
            assert k not in runs
            continue
        entry = runs[k]
        score = read((STUDY / row["result"]).parent / "audit.json")
        assert entry["execution_sha256"] == score["execution_sha256"]
        assert entry["plan_id"] == score["plan_id"]
        if row["task"] == "panel":
            result = read(STUDY / row["result"])
            assert set(entry["loaded_contacts"]) == set(result["maintained_contact_fraction"])
            for name, counts in entry["loaded_contacts"].items():
                assert counts["pulse_required"] == 500 and counts["pulse_missing"] == 0
                assert counts["required"] == result["required_loaded_contact_samples"][name]
                windows = counts["missing_windows_s"]
                assert all(stop > start >= 3.25 for start, stop in windows)
                assert sum(round((stop - start) * 1000) for start, stop in windows) == counts["missing"]
                assert 1 - counts["missing"] / counts["required"] == pytest.approx(
                    result["maintained_contact_fraction"][name]
                )
        for response, pulse in zip(entry["responses"], row["pulses"], strict=True):
            assert response["body"] == pulse["body"] and response["samples"] == 501
            for unit in ("m", "rad"):
                assert 0 <= response[f"end_{unit}"] <= response[f"peak_{unit}"] < np.inf


def test_pulse_excursion_uses_onset_and_quaternion_sign(monkeypatch):
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from measure_pmi_pulse import excursion

    pose = np.zeros((7, 7))
    pose[:, 6] = 1
    pose[1:6, 0] = [5.0, 6.0, 7.0, 6.0, 5.0]
    pose[2, 6] = -1
    pose[3, 5:] = [2**-0.5, 2**-0.5]
    time = np.arange(7) * 0.001
    r = excursion(time, pose, 0.001, 0.004, 0.001)
    assert r["peak_m"] == 2 and r["peak_rad"] == pytest.approx(np.pi / 2)
    assert r["end_m"] == r["end_rad"] == 0 and r["samples"] == 5
    with pytest.raises(ValueError, match="Missing"):
        excursion(time, pose, 0.001, 0.010, 0.001)
    with pytest.raises(ValueError, match="clock"):
        excursion(time * 1.1, pose, 0.001, 0.004, 0.001)
