"""MPU6050 (GY-521) IMU driver over I2C. Hardware validation pending.

Mpu6050 is an ImuBackend: its read_raw() returns a RawImuSample (accel in
m/s^2, gyro in deg/s, sensor axes), so it plugs into robodog.sensors.imu.Imu,
which does the axis remapping, plausibility checks and the complementary
filter. Like the simulated IMU, it knows nothing about pitch or roll.

What it does, using registers from the MPU-6000/6050 register map:

1. Reads WHO_AM_I (0x75). A genuine MPU6050 answers 0x68 whatever its
   address pin is set to; anything else is refused, so a wrong or clone
   chip is noticed at start-up instead of producing odd numbers later.
2. Writes PWR_MGMT_1 (0x6B) = 0x01: leave sleep mode (the chip powers up
   asleep) and clock from the X gyro, which the datasheet recommends over
   the internal oscillator.
3. Sets the digital low-pass filter (CONFIG 0x1A) and the gyro and
   accelerometer full-scale ranges (GYRO_CONFIG 0x1B, ACCEL_CONFIG 0x1C).
4. Each read is one 14-byte burst from ACCEL_XOUT_H (0x3B): accel x, y, z,
   temperature, gyro x, y, z, each a big-endian signed 16-bit number. One
   burst means all six values come from the same sample.

Conversion: the range sets the scale. At +/-2 g, 16384 counts = 1 g; each
doubling of the range halves the counts per g. Gyro: 131 counts per deg/s at
+/-250 deg/s, halving likewise. Readings at the edge of the range are
clipped by the chip, so the range must cover the biggest jolts expected.

Any I2C error is raised; Imu.read() turns it into a failed reading.

The bus is injected: anything with smbus2.SMBus's read_byte_data,
write_byte_data and read_i2c_block_data works, which is how the tests run
without hardware. open_mpu6050() opens a real bus on the Pi.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol

from robodog.config import check
from robodog.sensors.imu import GRAVITY_MS2, RawImuSample

WHO_AM_I = 0x75
PWR_MGMT_1 = 0x6B
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B

EXPECTED_WHO_AM_I = 0x68
CLOCK_PLL_X_GYRO = 0x01

# Full-scale range -> (register bits 4:3 value, counts per unit).
ACCEL_RANGES_G = {2: (0, 16384.0), 4: (1, 8192.0), 8: (2, 4096.0), 16: (3, 2048.0)}
GYRO_RANGES_DPS = {250: (0, 131.0), 500: (1, 65.5), 1000: (2, 32.8), 2000: (3, 16.4)}
# Accelerometer low-pass bandwidth (Hz) -> DLPF_CFG value. The gyro's is about the same.
DLPF_BANDWIDTH_HZ = {260: 0, 184: 1, 94: 2, 44: 3, 21: 4, 10: 5, 5: 6}


class Mpu6050Error(IOError):
    pass


class I2cBus(Protocol):
    def read_byte_data(self, address: int, register: int) -> int: ...
    def write_byte_data(self, address: int, register: int, value: int) -> None: ...
    def read_i2c_block_data(self, address: int, register: int, length: int) -> list[int]: ...


@dataclass(frozen=True)
class Mpu6050Config:
    i2c_bus: int
    address: int
    accel_range_g: int
    gyro_range_dps: int
    dlpf_hz: int

    def __post_init__(self):
        check(self.i2c_bus >= 0, "mpu6050.i2c_bus must be >= 0")
        check(self.address in (0x68, 0x69), "mpu6050.address must be 0x68 (AD0 low) or 0x69 (AD0 high)")
        check(self.accel_range_g in ACCEL_RANGES_G,
              f"mpu6050.accel_range_g must be one of {sorted(ACCEL_RANGES_G)}")
        check(self.gyro_range_dps in GYRO_RANGES_DPS,
              f"mpu6050.gyro_range_dps must be one of {sorted(GYRO_RANGES_DPS)}")
        check(self.dlpf_hz in DLPF_BANDWIDTH_HZ,
              f"mpu6050.dlpf_hz must be one of {sorted(DLPF_BANDWIDTH_HZ)}")


def _int16(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 0x10000 if value & 0x8000 else value


class Mpu6050:
    """MPU6050 backend for Imu. Configures the chip on construction."""

    def __init__(self, bus: I2cBus, config: Mpu6050Config):
        self._bus = bus
        self._config = config
        accel_bits, self._counts_per_g = ACCEL_RANGES_G[config.accel_range_g]
        gyro_bits, self._counts_per_dps = GYRO_RANGES_DPS[config.gyro_range_dps]

        who = bus.read_byte_data(config.address, WHO_AM_I)
        if who != EXPECTED_WHO_AM_I:
            raise Mpu6050Error(
                f"WHO_AM_I at 0x{config.address:02x} is 0x{who:02x}, expected 0x68: "
                "not an MPU6050 (a clone or a different chip?)"
            )
        bus.write_byte_data(config.address, PWR_MGMT_1, CLOCK_PLL_X_GYRO)
        bus.write_byte_data(config.address, CONFIG, DLPF_BANDWIDTH_HZ[config.dlpf_hz])
        bus.write_byte_data(config.address, GYRO_CONFIG, gyro_bits << 3)
        bus.write_byte_data(config.address, ACCEL_CONFIG, accel_bits << 3)

    def read_raw(self) -> RawImuSample:
        data = self._bus.read_i2c_block_data(self._config.address, ACCEL_XOUT_H, 14)
        if len(data) != 14:
            raise Mpu6050Error(f"expected 14 bytes from the MPU6050, got {len(data)}")
        words = [_int16(data[i], data[i + 1]) for i in range(0, 14, 2)]
        ax, ay, az, _temperature, gx, gy, gz = words
        g = GRAVITY_MS2 / self._counts_per_g
        dps = 1.0 / self._counts_per_dps
        return RawImuSample(accel=(ax * g, ay * g, az * g), gyro=(gx * dps, gy * dps, gz * dps))


def open_mpu6050(config: Mpu6050Config) -> tuple[Mpu6050, Any]:
    """Open the Pi's I2C bus and set up the MPU6050. Returns (driver, bus); close the bus when done."""
    from smbus2 import SMBus  # only needed on the Pi (requirements-pi.txt)

    bus = SMBus(config.i2c_bus)
    try:
        return Mpu6050(bus, config), bus
    except Exception:
        bus.close()
        raise
