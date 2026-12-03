"""Logging a simulated walk to CSV (pip install -r requirements-sim.txt)."""

import csv

import pytest

pytest.importorskip("mujoco")

from robodog.config import load_config  # noqa: E402
from robodog.mujoco_sim.walk_log import COLUMNS, log_walk  # noqa: E402

CFG = load_config()


def test_walk_log_has_one_row_per_step(tmp_path):
    path = tmp_path / "walk.csv"
    rows = log_walk(CFG, str(path), "flat", seconds=2.0)
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        assert tuple(reader.fieldnames) == COLUMNS
        data = list(reader)
    assert rows == len(data) == 100                  # 2 s at 50 Hz, no emergency stop
    assert all(r["estop"] == "" for r in data)
    assert float(data[-1]["sim_x_m"]) > float(data[0]["sim_x_m"])   # walked forward
    assert {r["stability"] for r in data[30:]} <= {"STABLE", "MARGINAL", "UNSTABLE"}
