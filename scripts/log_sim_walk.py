"""Log a simulated walk to CSV, one row per control step.

    pip install -r requirements-sim.txt
    python scripts/log_sim_walk.py --terrain side_slope [--seconds 8] [--out data/runs]

Writes <out>/sim_<terrain>.csv. Simulation only, placeholder physics: see
robodog/mujoco_sim/walk_log.py for the columns.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robodog.config import load_config  # noqa: E402
from robodog.mujoco_sim.terrain import TERRAINS  # noqa: E402
from robodog.mujoco_sim.walk_log import log_walk  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--terrain", choices=sorted(TERRAINS), default="flat")
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--out", default="data/runs")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, f"sim_{args.terrain}.csv")
    rows = log_walk(load_config(), path, args.terrain, args.seconds)
    print(f"{rows} steps -> {path}")


if __name__ == "__main__":
    main()
