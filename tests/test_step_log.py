import csv
import io
import math

from robodog.config import load_config
from robodog.control.stability import METRICS
from robodog.control.step_log import JOINTS, STEP_COLUMNS, step_row
from robodog.robot import build_control_loop
from robodog.sensors.simulated_sensors import SimulatedEchoBackend, SimulatedImuBackend
from robodog.servos.simulated_servo import SimulatedLx16aPort


def walk(steps):
    cfg = load_config()
    echo = SimulatedEchoBackend(cfg["ultrasonic"]["speed_of_sound_ms"])
    port = SimulatedLx16aPort.with_servos([j["servo_id"] for j in cfg["joints"]])
    now = [0.0]
    clock = lambda: now[0]  # noqa: E731
    loop = build_control_loop(cfg, SimulatedImuBackend(), echo, port, clock=clock,
                              sleep=lambda s: None)
    results = []
    for _ in range(steps):
        now[0] += loop.dt_s
        results.append(loop.step())
    return results


def test_row_has_exactly_the_columns():
    for result in walk(3):
        assert tuple(step_row(result)) == STEP_COLUMNS
    assert len(set(STEP_COLUMNS)) == len(STEP_COLUMNS)


def test_warm_up_row_has_no_stability_shares():
    first = step_row(walk(1)[0])            # the stability window is not full yet
    assert first["stability"] == "UNKNOWN"
    assert all(math.isnan(first[f"share_{m}"]) for m in METRICS)


def test_walking_row_matches_the_step():
    result = walk(60)[-1]
    row = step_row(result)
    assert row["step"] == result.step
    assert row["imu_pitch_deg"] == result.imu.pitch_deg
    assert row["stability"] == result.metrics.level.name
    shares = sum(row[f"share_{m}"] for m in METRICS)
    assert math.isclose(shares, row["stability_score"])
    assert row["stride_mm"] == result.adaptive.params.stride_length_mm
    assert all(isinstance(row[j], float) for j in JOINTS)
    assert row["estop"] == "" and row["rejected"] == ""


def test_rows_write_as_csv():
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=STEP_COLUMNS)
    writer.writeheader()
    for result in walk(30):
        writer.writerow(step_row(result))
    rows = list(csv.DictReader(io.StringIO(buf.getvalue())))
    assert len(rows) == 30
    assert rows[-1]["stability"] in ("STABLE", "MARGINAL", "UNSTABLE")
