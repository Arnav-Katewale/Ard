"""MPU6050 driver against a fake I2C bus (no hardware)."""

import math

import pytest

from robodog.config import ConfigError, build, load_config, section
from robodog.sensors import SensorStatus
from robodog.sensors.imu import GRAVITY_MS2, Imu, ImuConfig
from robodog.sensors.mpu6050 import (
    ACCEL_CONFIG, ACCEL_XOUT_H, CONFIG, GYRO_CONFIG, PWR_MGMT_1, WHO_AM_I,
    Mpu6050, Mpu6050Config, Mpu6050Error,
)

CFG = load_config()


class FakeBus:
    """Records writes; answers WHO_AM_I and the 14-byte data burst."""

    def __init__(self, who_am_i=0x68, words=(0, 0, 0, 0, 0, 0, 0)):
        self.who_am_i = who_am_i
        self.words = words
        self.writes = []
        self.fail_reads = False

    def read_byte_data(self, address, register):
        assert register == WHO_AM_I
        return self.who_am_i

    def write_byte_data(self, address, register, value):
        self.writes.append((address, register, value))

    def read_i2c_block_data(self, address, register, length):
        if self.fail_reads:
            raise OSError(121, "Remote I/O error")
        assert (register, length) == (ACCEL_XOUT_H, 14)
        out = []
        for w in self.words:
            w &= 0xFFFF
            out += [w >> 8, w & 0xFF]
        return out


def config(**overrides):
    values = dict(i2c_bus=1, address=0x68, accel_range_g=8, gyro_range_dps=500, dlpf_hz=21)
    values.update(overrides)
    return Mpu6050Config(**values)


def test_project_config_builds():
    cfg = build(Mpu6050Config, section(CFG, "mpu6050"), "mpu6050")
    assert cfg.address == 0x68


def test_setup_wakes_chip_and_sets_filter_and_ranges():
    bus = FakeBus()
    Mpu6050(bus, config(accel_range_g=8, gyro_range_dps=500, dlpf_hz=21))
    assert bus.writes == [
        (0x68, PWR_MGMT_1, 0x01),
        (0x68, CONFIG, 4),
        (0x68, GYRO_CONFIG, 1 << 3),
        (0x68, ACCEL_CONFIG, 2 << 3),
    ]


def test_wrong_chip_is_refused():
    with pytest.raises(Mpu6050Error, match="WHO_AM_I"):
        Mpu6050(FakeBus(who_am_i=0x70), config())


@pytest.mark.parametrize("range_g, counts_per_g", [(2, 16384), (4, 8192), (8, 4096), (16, 2048)])
def test_accel_scale(range_g, counts_per_g):
    bus = FakeBus(words=(0, 0, counts_per_g, 0, 0, 0, 0))
    raw = Mpu6050(bus, config(accel_range_g=range_g)).read_raw()
    assert raw.accel == pytest.approx((0.0, 0.0, GRAVITY_MS2))


@pytest.mark.parametrize("range_dps, counts_per_dps", [(250, 131), (500, 65.5), (1000, 32.8), (2000, 16.4)])
def test_gyro_scale(range_dps, counts_per_dps):
    counts = round(10 * counts_per_dps)            # 10 deg/s
    bus = FakeBus(words=(0, 0, 0, 0, counts, 0, 0))
    raw = Mpu6050(bus, config(gyro_range_dps=range_dps)).read_raw()
    assert raw.gyro[0] == pytest.approx(10.0, abs=0.01)


def test_negative_values_and_temperature_skipped():
    bus = FakeBus(words=(-4096, 2048, -32768, 12345, -655, 0, 32767))
    raw = Mpu6050(bus, config(accel_range_g=8, gyro_range_dps=500)).read_raw()
    assert raw.accel == pytest.approx((-GRAVITY_MS2, GRAVITY_MS2 / 2, -8 * GRAVITY_MS2))
    assert raw.gyro == pytest.approx((-10.0, 0.0, 32767 / 65.5))


def test_level_chip_through_imu_reads_zero_tilt():
    bus = FakeBus(words=(0, 0, 4096, 0, 0, 0, 0))      # 1 g on z at +/-8 g
    imu_cfg = build(ImuConfig, section(CFG, "imu"), "imu")
    reading = Imu(Mpu6050(bus, config()), imu_cfg, clock=lambda: 1.0).read()
    assert reading.status is SensorStatus.OK
    assert (reading.pitch_deg, reading.roll_deg) == pytest.approx((0.0, 0.0))


def test_bus_error_becomes_failed_imu_reading():
    bus = FakeBus(words=(0, 0, 4096, 0, 0, 0, 0))
    imu_cfg = build(ImuConfig, section(CFG, "imu"), "imu")
    imu = Imu(Mpu6050(bus, config()), imu_cfg, clock=lambda: 1.0)
    bus.fail_reads = True
    reading = imu.read()
    assert reading.status is SensorStatus.ERROR
    assert math.isnan(reading.pitch_deg)
    assert imu.consecutive_failures == 1


@pytest.mark.parametrize("bad", [dict(address=0x70), dict(accel_range_g=3),
                                 dict(gyro_range_dps=300), dict(dlpf_hz=50), dict(i2c_bus=-1)])
def test_bad_config_is_rejected(bad):
    with pytest.raises(ConfigError):
        config(**bad)
