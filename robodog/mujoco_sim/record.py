"""Record the simulated robot walking, as image frames or a GIF.

record_frames() runs the unchanged control loop on a terrain (like
runner.run) and, every 1/fps seconds of simulated time, renders one image
off-screen with a camera that follows the torso from one side, slightly above. The
images are simulation renders of a placeholder model, not footage of the
robot.

save_gif() needs imageio (requirements-sim.txt).
"""

from __future__ import annotations

from typing import Any

from robodog.mujoco_sim.backends import MujocoSim
from robodog.mujoco_sim.runner import build_sim_control_loop, run

CAMERA_DISTANCE_M = 0.9
CAMERA_AZIMUTH_DEG = 135.0     # a three-quarter side view
CAMERA_ELEVATION_DEG = -20.0   # slightly from above


def record_frames(
    cfg: dict[str, Any], terrain: str = "flat", seconds: float = 5.0,
    fps: float = 20.0, width: int = 320, height: int = 240,
) -> list:
    """Walk `seconds` on `terrain`; return the rendered frames (H x W x 3 uint8 arrays).

    Recording stops early if the control loop calls an emergency stop.
    """
    import mujoco

    if fps <= 0 or seconds <= 0:
        raise ValueError("fps and seconds must be positive")
    sim = MujocoSim(cfg, terrain=terrain)
    loop = build_sim_control_loop(cfg, sim)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    camera.trackbodyid = sim.model.body("torso").id
    camera.distance = CAMERA_DISTANCE_M
    camera.azimuth = CAMERA_AZIMUTH_DEG
    camera.elevation = CAMERA_ELEVATION_DEG

    frames = []
    start = sim.clock()
    next_frame_s = start
    with mujoco.Renderer(sim.model, height, width) as renderer:
        for result in run(loop, sim, seconds):
            if result.estop_reason:
                break
            # Control steps (50 Hz) are finer than frames, so at most one frame per step.
            if sim.clock() >= next_frame_s - 1e-9:
                renderer.update_scene(sim.data, camera)
                frames.append(renderer.render().copy())
                next_frame_s += 1.0 / fps
    return frames


def save_gif(frames: list, path: str, fps: float = 20.0) -> None:
    """Write frames as a looping GIF."""
    import imageio.v2 as imageio

    if not frames:
        raise ValueError("no frames to save")
    imageio.mimsave(path, frames, duration=1.0 / fps, loop=0)
