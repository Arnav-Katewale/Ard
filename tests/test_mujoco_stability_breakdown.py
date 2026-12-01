"""Stability score breakdown in the MuJoCo model (pip install -r requirements-sim.txt)."""

import pytest

pytest.importorskip("mujoco")

from robodog.config import load_config  # noqa: E402
from robodog.control.stability import METRICS  # noqa: E402
from robodog.mujoco_sim.stability_breakdown import breakdown  # noqa: E402

CFG = load_config()


def test_breakdown_adds_up():
    b = breakdown(CFG, "flat", seconds=3.0)
    assert b.estop_reason is None
    assert b.steps > 50                          # the window fills well before 3 s
    assert set(b.mean_contribution) == set(METRICS)
    assert sum(b.mean_contribution.values()) == pytest.approx(b.mean_score)
    assert sum(b.level_share.values()) == pytest.approx(1.0)
    assert all(v >= 0 for v in b.mean_contribution.values())


def test_breakdown_is_empty_before_the_window_fills():
    b = breakdown(CFG, "flat", seconds=0.1)      # shorter than min_samples steps
    assert b.steps == 0
