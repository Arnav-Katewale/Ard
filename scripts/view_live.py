"""Watch the control loop walk the simulated robot in MuJoCo's interactive viewer.

    pip install -r requirements-sim.txt
    python scripts/view_live.py [--terrain ramp] [--seconds 30]

The control loop runs at its configured rate and the simulation is paced to
wall-clock time, so one simulated second takes about one real second. Close
the window to stop. The robot stops walking if the control loop calls an
emergency stop (the reason is printed). Simulation only.
"""

from __future__ import annotations

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robodog.config import load_config  # noqa: E402
from robodog.mujoco_sim.backends import MujocoSim  # noqa: E402
from robodog.mujoco_sim.runner import build_sim_control_loop, run  # noqa: E402
from robodog.mujoco_sim.terrain import TERRAINS  # noqa: E402


def main() -> None:
    import mujoco.viewer

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--terrain", choices=sorted(TERRAINS), default="flat")
    parser.add_argument("--seconds", type=float, default=30.0)
    args = parser.parse_args()

    cfg = load_config()
    sim = MujocoSim(cfg, terrain=args.terrain)
    loop = build_sim_control_loop(cfg, sim)
    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        viewer.cam.trackbodyid = sim.model.body("torso").id
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.distance = 0.9
        wall_start, sim_start = time.monotonic(), sim.clock()
        for result in run(loop, sim, args.seconds):
            if not viewer.is_running():
                break
            if result.estop_reason:
                print(f"emergency stop: {result.estop_reason}")
                break
            viewer.sync()
            # Pace to real time: wait until wall-clock time catches up with sim time.
            ahead = (sim.clock() - sim_start) - (time.monotonic() - wall_start)
            if ahead > 0:
                time.sleep(ahead)
        print(f"walked {sim.torso_position_m()[0]:.2f} m in {sim.clock() - sim_start:.1f} s of simulated time")


if __name__ == "__main__":
    main()
