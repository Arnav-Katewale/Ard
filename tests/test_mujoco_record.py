"""Off-screen recording of the simulated robot (pip install -r requirements-sim.txt)."""

import pytest

mujoco = pytest.importorskip("mujoco")

import numpy as np  # noqa: E402  (installed with mujoco)

from robodog.config import load_config  # noqa: E402
from robodog.mujoco_sim.record import record_frames, save_gif  # noqa: E402

CFG = load_config()


def test_frames_have_the_requested_count_and_size():
    frames = record_frames(CFG, "flat", seconds=1.0, fps=10.0, width=160, height=120)
    assert len(frames) in (10, 11)              # one per 0.1 s; the last may land on the edge
    assert all(f.shape == (120, 160, 3) and f.dtype == np.uint8 for f in frames)


def test_frames_change_as_the_robot_walks():
    frames = record_frames(CFG, "flat", seconds=1.0, fps=5.0, width=160, height=120)
    diff = np.abs(frames[-1].astype(int) - frames[0].astype(int)).mean()
    assert diff > 1.0                           # the legs moved between first and last frame


def test_invalid_rates_rejected():
    with pytest.raises(ValueError):
        record_frames(CFG, "flat", seconds=1.0, fps=0.0)


def test_gif_reads_back(tmp_path):
    imageio = pytest.importorskip("imageio.v2")
    frames = record_frames(CFG, "bumps", seconds=0.5, fps=10.0, width=80, height=60)
    path = tmp_path / "walk.gif"
    save_gif(frames, str(path), fps=10.0)
    back = imageio.mimread(str(path))
    assert len(back) == len(frames)
    assert back[0].shape[:2] == (60, 80)


def test_empty_gif_rejected(tmp_path):
    with pytest.raises(ValueError):
        save_gif([], str(tmp_path / "x.gif"))
