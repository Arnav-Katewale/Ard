"""Log a simulated walk, one CSV row per control step.

Each row is robodog.control.step_log.step_row() (what the robot measured and
decided) plus the simulator's ground truth, which the robot cannot know:
true body pitch and roll, and torso position. Simulation only, placeholder
physics.
"""

from __future__ import annotations

import csv
from typing import Any

from robodog.control.step_log import STEP_COLUMNS, step_row
from robodog.mujoco_sim.backends import MujocoSim
from robodog.mujoco_sim.runner import build_sim_control_loop, run

TRUTH_COLUMNS = ("sim_true_pitch_deg", "sim_true_roll_deg", "sim_x_m", "sim_y_m", "sim_z_m")
COLUMNS = STEP_COLUMNS + TRUTH_COLUMNS


def log_walk(cfg: dict[str, Any], path: str, terrain: str = "flat", seconds: float = 8.0) -> int:
    """Walk `seconds` on `terrain`, writing every step to `path`; return the row count.

    The emergency-stop step is written too (its estop column is set), then logging stops.
    """
    sim = MujocoSim(cfg, terrain=terrain)
    loop = build_sim_control_loop(cfg, sim)
    rows = 0
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        for result in run(loop, sim, seconds):
            pitch, roll = sim.body_pitch_roll_deg()
            x, y, z = sim.torso_position_m()
            writer.writerow({**step_row(result), "sim_true_pitch_deg": pitch, "sim_true_roll_deg": roll,
                             "sim_x_m": x, "sim_y_m": y, "sim_z_m": z})
            rows += 1
            if result.estop_reason:
                break
    return rows
