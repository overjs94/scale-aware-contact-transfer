"""Power and no-slip checks independent of MuJoCo playback."""

from pathlib import Path

import numpy as np
import pytest

from contact_transfer.rolling_pmi import root, split, with_rolling_pmi


def test_two_cell_mass_root_endpoint_match():
    def mass(x):
        return root(np.array([[2.0 + x[0] ** 2, 0.3], [0.3, 1.0 + x[1] ** 2]]))

    a, b = np.array([0.2, 0.3]), np.array([0.25, 0.38])
    za, zb = np.array([0.3, 0.1]), np.array([0.4, 0.2])
    m, z, S = split(a, b, za, zb, mass(a), mass(b), 0.1, mass)
    np.testing.assert_allclose(m - a, 0.1 * np.linalg.solve(S + mass(a), za + z), atol=1.0e-11)
    np.testing.assert_allclose(b - m, 0.1 * np.linalg.solve(S + mass(b), zb + z), atol=1.0e-11)
    with pytest.raises(ValueError):
        root(np.diag([1.0, 0.0]))


def test_reduced_carry_keeps_original_drive_and_hashes_loads(monkeypatch, tmp_path):
    pytest.importorskip("clarabel")
    if not Path(".cache/rby1/base_collision_9.obj").is_file():
        pytest.skip("RBY drive meshes required")
    monkeypatch.syspath_prepend(str(Path("tools").resolve()))
    from run_rolling_pmi import ROOT, seed

    plan = seed(ROOT / "mobile", tmp_path)
    old = plan.plan_id()
    new = with_rolling_pmi(plan)
    assert new.rolling.checks["seed_id"] == old == plan.plan_id()
    assert new.plan_id() != old
    assert new.rolling.checks["cells"] == 256
    assert new.rolling.checks["work_J"] < 1.0e-8
    assert new.rolling.checks["tool_frame"] <= 2.0e-5
    np.testing.assert_array_equal(new.q, plan.q)
    np.testing.assert_array_equal(new.v, plan.v)
    loads, tau = new.rolling.sample(new.rolling.times[24])
    np.testing.assert_allclose(loads, new.rolling.loads[24])
    np.testing.assert_allclose(tau, new.rolling.torque[24])
    original = new.plan_id()
    new.rolling.torque[0, 0] += 0.01
    assert original != new.plan_id()
    with pytest.raises(ValueError):
        with_rolling_pmi(new)
