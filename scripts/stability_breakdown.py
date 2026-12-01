"""Show which stability metric drives the score on each MuJoCo terrain.

    pip install -r requirements-sim.txt
    python scripts/stability_breakdown.py [--seconds 8]

Simulation only, placeholder physics and reference values:
see robodog/mujoco_sim/stability_breakdown.py.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robodog.config import load_config  # noqa: E402
from robodog.control.stability import METRICS  # noqa: E402
from robodog.mujoco_sim.stability_breakdown import LEVELS, breakdown  # noqa: E402

TERRAINS = ("flat", "side_slope", "ramp", "bumps")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=8.0)
    args = parser.parse_args()

    cfg = load_config()
    header = ["Terrain", *METRICS, "score", *(level.name for level in LEVELS), "e-stop"]
    print("| " + " | ".join(header) + " |")
    print("|" + "---|" * len(header))
    for terrain in TERRAINS:
        b = breakdown(cfg, terrain, args.seconds)
        cells = [terrain]
        cells += [f"{b.mean_contribution[k]:.2f}" for k in METRICS]
        cells.append(f"{b.mean_score:.2f}")
        cells += [f"{100 * b.level_share[level]:.0f}%" for level in LEVELS]
        cells.append(b.estop_reason or "none")
        print("| " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
