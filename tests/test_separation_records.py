"""Cross-check the archived ablation, including failed physical trials."""

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

BASE = Path(__file__).resolve().parents[1] / "docs/validation"
STUDY = BASE / "pmi-envelope"
PREVIOUS = BASE / "pmi-handoff"
MODES = ("on", "off")
METHODS = ("ipopt", "ci-ddp-merit")


def read(src):
    return json.loads(src.read_text())


def digest(src):
    return hashlib.sha256(src.read_bytes()).hexdigest()


def test_timing_same_clock_and_prefix():
    r = read(PREVIOUS / "control/panel/off/ipopt/audit.json")
    for name in ("baseline", "final-loop"):
        data = read(STUDY / (name + ".json"))
        assert data["execution_sha256"] == r["execution_sha256"]
        assert data["plan_id"] == r["plan_id"]
        assert data["matching_prefix_s"] == 3.75
        for stats in data["callbacks"].values():
            assert stats["all"]["samples"] == 1750
            assert stats["with_solve"]["samples"] == 175
            assert stats["without_solve"]["samples"] == 1575
            assert 0 <= stats["all"]["over_budget"] <= 1750


@pytest.mark.parametrize("mode", MODES)
def test_panel_handoff_and_gripper_force_records(mode):
    for method in METHODS:
        folder = STUDY / "panel" / mode / method
        prior = read(PREVIOUS / "control/panel" / mode / method / "audit.json")
        r, a = read(folder / "result.json"), read(folder / "audit.json")
        assert prior["execution_sha256"] == a["prior_execution_sha256"]
        assert prior["plan_id"] == a["original_plan_id"] == a["plan_id"]
        assert a["external_disturbances"] == prior["dwell"]["pulses"]
        assert a["matched_ticks"] == round(1000 * a["first_response_s"]) > 21000
        assert max(a["maximum_response_N"]) <= 4.0
        assert r["online_allocation"]["policy"]["separation_damping_Ns_m"] == 1500.0
        assert a["passed"] and r["execution_passed"] and not r["effort_limit_events"]
        assert all(v["missing"] == 0 for v in a["contacts"].values())
        assert all(v["failed_samples"] == 0 for v in a["forces"].values())
    for task in ("box", "assembly"):
        folder = PREVIOUS / "novel" / task / mode / "ipopt"
        new = read(STUDY / f"{task}-{mode}.json")
        old = read(folder / "audit.json")
        report = read(folder / "result.json")
        assert new["execution_sha256"] == old["execution_sha256"] and new["plan_id"] == old["plan_id"]
        assert new["sample_dt_s"] == 0.001 and new["jaw_ticks"] == round(old["duration_s"] * 1000)
        assert set(new["interfaces"]) == set(report["jaw_force"])
        for name, v in new["interfaces"].items():
            assert v["holding_ticks"] == report["required_loaded_contact_samples"][name]
            assert v["samples"] == v["holding_ticks"] + int(v["loaded_terminal_state"])
            assert (
                v["original_samples"]
                == report["sampled_interface_wrench_capability"]["interfaces"][name]["samples"]
            )
            assert v["max_accepted_residual"] < 1e-7 and v["max_sensor_difference_N"] < 1e-8
            assert v["failed_samples"] == v["pad_contact_missing_ticks"] == v["pad_overload_ticks"] == 0
            np.testing.assert_allclose(
                v["pad_max_N"], report["jaw_force"][name]["all_time_maximum_per_jaw_N"], rtol=0, atol=1e-8
            )


def test_matched_box_and_full_confirmations(monkeypatch):
    monkeypatch.syspath_prepend(str(BASE.parents[1] / "tools"))
    from benchmark_margin_pairs import make_pulse

    d = read(STUDY / "design.json")
    sweep = read(STUDY / "refine.json")
    assert sweep["parent_sha256"] == digest(STUDY / "design.json")
    assert len(d["cases"]) == 34 and len(sweep["cases"]) == 7
    assert d["common_radius"] == min(v["rho"] for v in d["keys"].values())
    for mode, key in d["keys"].items():
        assert key["key_sha256"] == digest(BASE / "pmi-target/panda/panel" / mode / "keys/key0.npz")
        assert len(set(tuple(v["vertex"]) for v in key["rows"])) == 64
        assert all(v["residual"] < 2e-6 and v["radius"] >= key["rho"] - 2e-5 for v in key["rows"])
    for name, design in (("screen", d), ("sweep", sweep), ("ci-ddp", sweep)):
        trials = read(STUDY / (name + ".json"))
        assert len(trials["pairs"]) == trials["count"] == len(design["cases"])
        assert trials["max_utilization"] <= 1.0
        for pair, case in zip(trials["pairs"], design["cases"], strict=True):
            assert pair["on"]["pulse"] == pair["off"]["pulse"]
            p = pair["on"]["pulse"]
            expected = make_pulse(design, case, p["body"])
            assert p["start"] == expected.start and p["duration"] == expected.duration
            np.testing.assert_allclose(
                p["moment_world_Nm"], expected.moment_world_Nm, atol=1.0e-12, rtol=0
            )
            np.testing.assert_allclose(p["force_world_N"], expected.force_world_N, atol=1.0e-12, rtol=0)
            for mode in MODES:
                row = pair[mode]
                assert row["name"] == case["name"] and row["mode"] == mode
                assert 0 < max(row["component_utilization"]) == row["peak_utilization"] <= 1.0
                assert row["dwell_passed"] == (
                    row["minimum_retention"] >= 0.99
                    and row["absolute"]["peak_m"] <= 0.008
                    and row["absolute"]["peak_rad"] <= 0.06
                    and row["force_violations"] == row["saturations"] == 0
                )
        for mode in MODES:
            assert trials["passed"][mode] == sum(row[mode]["dwell_passed"] for row in trials["pairs"])
        if name == "screen":
            assert trials["passed"] == dict(on=26, off=26)
            continue
        assert trials["only"] == dict(on=["c15_900", "c15_925"], off=[])
        pair = next(v for v in trials["pairs"] if v["on"]["name"] == "c15_950")
        method = "ipopt" if name == "sweep" else "ci-ddp-merit"
        folder = STUDY / "full/corner15" / method
        data = np.genfromtxt(folder / "dwell.csv", delimiter=",", names=True)
        np.testing.assert_allclose(data["time_s"], np.arange(2100, 3901) / 1000)
        for mode in MODES:
            a, r = read(folder / mode / "audit.json"), read(folder / mode / "result.json")
            assert pair[mode]["sample_sha256"] == a["dwell_sha256"]
            assert a["external_disturbances"] == [pair[mode]["pulse"]]
            assert a["original_execution_passed"] == r["execution_passed"]
            assert not a["strict_continuity_passed"] and not pair[mode]["dwell_passed"]
            assert abs(data[mode + "_mm"].max() - 1000 * pair[mode]["absolute"]["peak_m"]) < 1.0e-7
