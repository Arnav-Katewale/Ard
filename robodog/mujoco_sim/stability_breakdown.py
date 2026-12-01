"""Which stability metric drives the score while the simulated robot walks.

breakdown() runs the unchanged control loop on a terrain and, at every
control step that has a full stability window, records the monitor's level
and each metric's contribution to the score (weight * metric / reference,
see robodog/control/stability.py). It returns the average contribution of
each metric and the share of time spent at each level.

The monitor sees what the robot would see (the IMU readings), not the
simulator's true tilt. Simulation only, with placeholder physics and the
placeholder reference values from config/robot.toml.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from robodog.control.stability import METRICS, StabilityLevel
from robodog.mujoco_sim.backends import MujocoSim
from robodog.mujoco_sim.runner import build_sim_control_loop, run

LEVELS = (StabilityLevel.STABLE, StabilityLevel.MARGINAL, StabilityLevel.UNSTABLE)


@dataclass(frozen=True)
class Breakdown:
    terrain: str
    steps: int                              # control steps with a full stability window
    mean_contribution: dict[str, float]     # per metric; they add up to mean_score
    mean_score: float
    level_share: dict[StabilityLevel, float]  # fraction of those steps at each level
    estop_reason: str | None


def breakdown(cfg: dict[str, Any], terrain: str = "flat", seconds: float = 8.0) -> Breakdown:
    """Walk `seconds` on `terrain` with the config as it is; stop early at an emergency stop."""
    sim = MujocoSim(cfg, terrain=terrain)
    loop = build_sim_control_loop(cfg, sim)
    totals = {k: 0.0 for k in METRICS}
    levels = {level: 0 for level in LEVELS}
    steps, estop = 0, None
    for result in run(loop, sim, seconds):
        if result.estop_reason:
            estop = result.estop_reason
            break
        m = result.metrics
        if m is None or m.level not in levels:
            continue                        # window still filling (UNKNOWN)
        steps += 1
        levels[m.level] += 1
        for k in METRICS:
            totals[k] += m.contributions[k]
    if steps == 0:
        nan = math.nan
        return Breakdown(terrain, 0, {k: nan for k in METRICS}, nan,
                         {level: nan for level in LEVELS}, estop)
    mean = {k: totals[k] / steps for k in METRICS}
    return Breakdown(
        terrain=terrain,
        steps=steps,
        mean_contribution=mean,
        mean_score=sum(mean.values()),
        level_share={level: levels[level] / steps for level in LEVELS},
        estop_reason=estop,
    )
