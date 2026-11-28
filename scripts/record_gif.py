"""Record the simulated robot walking on a terrain as a GIF.

    pip install -r requirements-sim.txt
    python scripts/record_gif.py --terrain flat [--seconds 5] [--fps 15] [--out docs/sim]

Simulation render of a placeholder model, not footage of the robot.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robodog.config import load_config  # noqa: E402
from robodog.mujoco_sim.record import record_frames, save_gif  # noqa: E402
from robodog.mujoco_sim.terrain import TERRAINS  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--terrain", choices=sorted(TERRAINS), default="flat")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
    parser.add_argument("--out", default="docs/sim")
    args = parser.parse_args()

    frames = record_frames(load_config(), args.terrain, args.seconds, args.fps, args.width, args.height)
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, f"{args.terrain}.gif")
    save_gif(frames, path, args.fps)
    print(f"{len(frames)} frames -> {path} ({os.path.getsize(path) / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
