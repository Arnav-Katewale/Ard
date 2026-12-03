"""One CSV row per control-loop step, for logging walks and analysing them later.

step_row() turns a StepResult into a dict keyed by STEP_COLUMNS: what the
robot measured (IMU, sonar), what the control code decided (obstacle state,
stability level, score and each metric's share of it, gait settings, body
corrections, gait phase, joint targets) and whether anything was rejected or
stopped. It uses only what the control loop itself sees, so the same rows
can be written on the Raspberry Pi or in simulation. Standard library only.

Values the step did not produce (no sonar reading, warm-up before the
stability window fills, an emergency stop before the gait ran) are left
blank or NaN.

    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=STEP_COLUMNS)
        writer.writeheader()
        writer.writerow(step_row(result))
"""

from __future__ import annotations

from typing import Any

from robodog.control.control_loop import StepResult
from robodog.control.stability import METRICS
from robodog.kinematics import LEGS

JOINTS = tuple(f"{leg}_{joint}" for leg in LEGS for joint in ("hip", "knee"))

STEP_COLUMNS = (
    "step", "t_s",
    "accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
    "imu_pitch_deg", "imu_roll_deg", "imu_status",
    "sonar_cm", "sonar_status",
    "obstacle_state", "stability", "stability_score",
    *(f"share_{m}" for m in METRICS),
    "stride_mm", "step_height_mm", "cycle_time_s", "pitch_corr_deg", "roll_corr_deg",
    "gait_phase", *JOINTS,
    "rejected", "estop",
)


def step_row(result: StepResult) -> dict[str, Any]:
    """The CSV row for one control step (keys are STEP_COLUMNS)."""
    imu, sonar, metrics, adaptive = result.imu, result.ultrasonic, result.metrics, result.adaptive
    row: dict[str, Any] = {
        "step": result.step,
        "t_s": imu.timestamp_s,
        "accel_x": imu.accel_x, "accel_y": imu.accel_y, "accel_z": imu.accel_z,
        "gyro_x": imu.gyro_x, "gyro_y": imu.gyro_y, "gyro_z": imu.gyro_z,
        "imu_pitch_deg": imu.pitch_deg, "imu_roll_deg": imu.roll_deg,
        "imu_status": imu.status.name,
        "sonar_cm": sonar.distance_cm if sonar else "",
        "sonar_status": sonar.status.name if sonar else "",
        "obstacle_state": adaptive.obstacle.name if adaptive else "",
        "stability": metrics.level.name if metrics else "",
        "stability_score": metrics.score if metrics else "",
        "rejected": result.rejected or "",
        "estop": result.estop_reason or "",
    }
    for m in METRICS:
        row[f"share_{m}"] = metrics.contributions.get(m, "") if metrics else ""
    p = adaptive.params if adaptive else None
    row["stride_mm"] = p.stride_length_mm if p else ""
    row["step_height_mm"] = p.step_height_mm if p else ""
    row["cycle_time_s"] = p.cycle_time_s if p else ""
    row["pitch_corr_deg"] = adaptive.correction.pitch_deg if adaptive else ""
    row["roll_corr_deg"] = adaptive.correction.roll_deg if adaptive else ""
    row["gait_phase"] = result.phase if result.phase is not None else ""
    targets = result.joint_targets or {}
    for j in JOINTS:
        row[j] = targets.get(j, "")
    return {column: row[column] for column in STEP_COLUMNS}
