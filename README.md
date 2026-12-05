# RoboDog: adaptive-control software

[![tests](https://github.com/Arnav-Katewale/Ard/actions/workflows/tests.yml/badge.svg?branch=adaptive-control-software)](https://github.com/Arnav-Katewale/Ard/actions/workflows/tests.yml)

A student engineering project by Arnav Katewale: a low-cost quadruped robot dog,
controlled by a Raspberry Pi 5, that is designed to notice when its own walking becomes
unstable and adjust how it walks in response.

> **Engineering question:** Can a low-cost quadruped robot recognize when its gait is
> unstable and change its own movement in real time using onboard sensors and
> Raspberry Pi 5 computation?

You are looking at the **`adaptive-control-software` branch**. The project so far:

1. **Existing RoboDog hardware work** ([`main` branch](https://github.com/Arnav-Katewale/Ard/tree/main)).
   The Raspberry Pi 5 and the servo system were brought up and physically tested:
   servos driven from the Pi through a USB HID servo controller, measured movement
   tests, servo ID work, wiring documentation and hardware troubleshooting, all recorded
   in the [DEVLOG](https://github.com/Arnav-Katewale/Ard/blob/main/DEVLOG.md).
2. **This branch: the next step.** Control software that uses the IMU and the
   ultrasonic sensor to adjust the gait while walking: calibration, stability
   measurement, PID tilt correction, obstacle response and adaptive gait. It is
   written, tested and validated in simulation, but it **has not yet been integrated
   with the physical robot**.
3. **Next integration step.** The gait now uses the robot's real 2-joint legs and
   servo IDs. What remains is to connect it to the existing USB HID servo interface
   from `main`.

| | |
|---|---|
| **Robot hardware** | Raspberry Pi 5 · 9 LX-16A bus servos (hip + knee on each of 4 legs, plus a head servo) · Hiwonder USB HID servo controller · MPU6050 (GY-521) IMU · HC-SR04 ultrasonic sensor |
| **Physically tested so far** (on `main`) | Pi-to-servo control over USB HID, measured servo movement tests, servo ID setup |
| **This branch** | Python 3.11+, standard library only (MuJoCo optional) · 300 automated tests · full control loop validated on simulated sensor input · the same loop walking a MuJoCo physics model (simulation only) |
| **Not yet done** | Running this branch's adaptive control on the physical robot |

## Run it (no hardware needed)

Create and activate a virtual environment (Python 3.11 or newer):

```bash
# Windows (PowerShell)
python -m venv .venv
.venv\Scripts\Activate.ps1

# macOS / Linux / Raspberry Pi
python3 -m venv .venv
source .venv/bin/activate
```

Then, in the activated environment:

```bash
pip install -r requirements.txt     # only pytest; the robot code needs no extra packages
python -m pytest                    # 300 tests (39 need MuJoCo, see below)
python tools/run_control_validation.py
```

The validation runner first calibrates a simulated IMU and prints a PASS/FAIL report.
It then runs 14 seconds of simulated time: the body is tilted by scripted roll and pitch
disturbances while a simulated obstacle approaches from 150 cm to 10 cm. Every second it
prints the tilt reported by the simulated IMU, the obstacle state, the stability score,
the current gait parameters, the body corrections and the joint angles sent to each leg.
It ends with a summary (commands accepted or rejected, emergency stops, obstacle state
changes). Add `--csv data/runs/validation.csv` to save every control step.

## Software model vs. the physical robot

This branch was developed as the next control-system iteration. Its first version used
3-joint legs and a 12-joint configuration, written before being reconciled with the
robot's 2-servo-per-leg geometry. The leg model and joint configuration have since been
switched to match the robot; the remaining differences are integration steps:

| Part of this branch | Software model today | Physical robot | Integration work |
|---|---|---|---|
| Leg kinematics (`robodog/kinematics.py`) | 2 joints per leg (hip pitch, knee); the 3-joint version is kept as a tested reference | 2 servos per leg (hip, knee) | Check angles and directions on the robot with it lifted |
| Joint configuration (`config/robot.toml`) | 8 leg joints with the real servo IDs (FL 1/2, FR 3/4, RL 5/6, RR 7/8); head servo 9 not driven | 8 leg servos + 1 head servo | Replace placeholder limits, neutral angles and directions with measured values |
| Roll correction | Per-leg height changes, done with hip + knee | Same | Check the correction range on the robot |
| Servo communication (`robodog/servos/lx16a.py`) | LX-16A servo-level serial packets (the protocol a BusLinker passes straight through) | The robot uses the Hiwonder **USB HID** controller, which has its own command framing | Add a backend that drives the existing HID `Controller` from `main`, behind the same joint-safety layer |
| Emergency stop | Servo `MOVE_STOP` command | HID controller offers position and unload commands | Map the stop behaviour onto the HID controller's commands |

The control layers above the leg model (calibration, stability metrics, PID, obstacle
states, adaptive gait, safety checks) do not depend on the number of joints and are
unchanged by the switch to 2-joint legs. The 3-joint code stays in place as a tested
reference.

## Project status

### Physical work already completed (on `main`)

- Servo bring-up from the Raspberry Pi through the USB HID servo controller
- Measured servo movement tests with position read-back (up to ~120° of travel, within
  about 0.5°), recorded in the DEVLOG
- Servo ID work, including resolving a duplicate-ID clash with the BusLinker
- Raspberry Pi 5 setup and troubleshooting
- Wiring documentation: power plan, Pi pin map, HC-SR04 Echo voltage divider

At the time of the latest DEVLOG entry, five of the nine servos had been bench-tested,
and the MPU6050 and HC-SR04 were not yet wired.

### Implemented and validated in software (this branch)

"Validated in software" means only this: exercised by automated tests with known inputs,
and by an end-to-end run of the control code against simulated sensors and a simulated
servo bus. None of this branch's code has been run on the physical robot.

- **IMU interface:** timestamped acceleration and rotation readings, rejection of bad
  readings, pitch/roll from a complementary filter (gyro + accelerometer)
- **Ultrasonic interface:** time-of-flight distance, timeouts, range checks
- **LX-16A servo protocol:** packet encoding and parsing for move, stop, torque and
  position/voltage/temperature reads, checked byte-for-byte against the protocol
- **Joint safety:** limits, all-or-nothing commands, speed limit, emergency-stop logic
- **IMU calibration algorithms:** gyro bias, mounting tilt and noise from stationary
  data, with a PASS/FAIL validation report (validated on simulated data only)
- **Leg kinematics:** inverse and forward kinematics for the physical 2-joint (hip +
  knee) leg, used by the gait; the earlier 3-joint version is kept as a reference
- **Trot gait generator:** foot paths as a function of gait phase
- **Stability metrics:** RMS tilt, peak tilt, rocking and vibration, combined score
- **Obstacle-state logic:** CLEAR / CAUTION / NEAR / STOP with hysteresis
- **PID controller:** output limits and anti-windup
- **Adaptive gait controller:** PID tilt correction plus stride, step height and speed
  changes, all rate-limited
- **Closed-loop control flow:** wires everything together, with emergency-stop triggers
- **Simulation-based validation:** `tools/run_control_validation.py`
- **MuJoCo physics simulation:** the unchanged control loop walking a placeholder model
  on five test terrains, with a fixed vs adaptive comparison (simulation only)
- **Automated tests:** 300 tests, no hardware needed. GitHub Actions
  ([`.github/workflows/tests.yml`](.github/workflows/tests.yml)) runs them on every push:
  the core tests on Python 3.11 and 3.12 without MuJoCo, then the full suite with
  MuJoCo plus a short run of the simulation scripts. CI tests software and
  simulation only, not the physical robot.

### Hardware-facing code in this branch; physical validation pending

- **Raspberry Pi 5 HC-SR04 backend** (`lgpio`; Trig on GPIO23, Echo on GPIO24 through
  the divider, matching the wiring map on `main`); physical wiring and sensor
  validation pending
- **LX-16A serial backend** (pyserial); suited to a serial link such as the BusLinker,
  not to the robot's HID controller; not yet run against servos
- **MPU6050 I2C driver** (`smbus2`): checks the chip ID, wakes the chip, sets the
  ranges and low-pass filter, and reads accel + gyro in one burst; tested only
  against a fake I2C bus, not yet run on the chip. Ranges and filter are placeholders
- **IMU calibration routine:** works with any IMU backend, including the MPU6050
  driver; physical calibration pending
- **Configuration values:** every value in `config/robot.toml` marked `PLACEHOLDER`
  (dimensions, joint limits, servo IDs, PID gains, thresholds) is a starting value,
  not a measurement

### Not built or measured yet

- Servo backend connecting this branch to the existing USB HID controller code
- Ultrasonic calibration against known distances
- Tuning the complementary filter weight on real walking data
- Raspberry Pi 5 control-loop timing and latency measurements
- Physical walking gait tuning
- Logged walking experiments and plots
- Fixed-gait vs adaptive-gait comparison on the physical robot
- Automated gait parameter optimization

The servo tests on `main` are the project's physical measurements so far. This branch
adds no hardware results and claims none.

## What's next

1. **Integrate with the real robot:** an
   HID servo backend behind the joint-safety layer.
2. **Sensor bring-up and calibration:** wire the MPU6050 and HC-SR04, calibrate the IMU
   on the robot, and measure ultrasonic accuracy at known distances.
3. **Geometry:** measure the real leg dimensions and joint limits, and check the
   kinematics on the robot with it lifted.
4. **Baseline walking:** open-loop trot with logged stability metrics.
5. **The core experiment:** tune the gyro + accelerometer filter on real walking data,
   then compare fixed and adaptive gait on
   the same tests and see whether adaptive control measurably reduces tilt.

## How it works

```
 IMU ─► calibration ─► pitch / roll ─► stability metrics ─┐
                                                          ├─► adaptive gait
 ultrasonic ─► distance ─► obstacle state ────────────────┘   (PID + rate limits)
                                                                     │ gait parameters,
                                                                     ▼ body corrections
                                                             trot gait generator
                                                                     │ foot positions
                                                                     ▼
                                                             inverse kinematics
                                                                     │ joint angles
                                                                     ▼
                                                             joint safety layer ─► LX-16A servos
                                                                                        │
              sensors measure how the body actually moved  ◄────────────────────────────┘
```

| Module | Responsibility |
|---|---|
| `robodog/sensors/imu.py` | Timestamped raw accel/gyro, axis remapping, validation, complementary-filter pitch/roll |
| `robodog/sensors/mpu6050.py` | MPU6050 I2C driver (`smbus2`): chip check, ranges, low-pass filter, burst read, unit conversion |
| `robodog/sensors/ultrasonic.py` | Time-of-flight distance, timeouts, range checks, Pi 5 `lgpio` backend |
| `robodog/servos/lx16a.py` | LX-16A servo-level serial protocol: move, stop, torque, read position/voltage/temperature |
| `robodog/servos/joint.py` | Joint limits, all-or-nothing commands, speed limit, latched emergency stop |
| `robodog/calibration/calibration.py` | Stationary IMU calibration, JSON save/load, PASS/FAIL validation report |
| `robodog/kinematics.py` | 2-joint (hip + knee) leg forward and inverse kinematics; 3-joint reference |
| `robodog/control/stability.py` | Sliding-window stability metrics and composite score |
| `robodog/control/obstacle.py` | CLEAR / CAUTION / NEAR / STOP with hysteresis |
| `robodog/control/pid.py` | PID with output limits and anti-windup |
| `robodog/control/gait_controller.py` | Phase-based trot foot trajectories with body attitude offsets |
| `robodog/control/adaptive_gait.py` | Combines IMU, stability and obstacle input into smoothed gait parameters |
| `robodog/control/control_loop.py` | One closed-loop step plus emergency-stop triggers |
| `robodog/robot.py` | Builds the loop from config with any set of backends (simulated or hardware) |
| `robodog/simulation.py` | Simulated sensor input and a toy body model for software validation |
| `robodog/mujoco_sim/model.py` | MuJoCo physics model of the robot, generated from the config (placeholder masses, stiffness and friction) |
| `robodog/mujoco_sim/backends.py`, `runner.py` | Simulated IMU, sonar and LX-16A servo port, so the unchanged control loop drives the MuJoCo model |
| `robodog/mujoco_sim/terrain.py` | Test terrains for the MuJoCo model: flat, side slope, ramp, bumps, wall (placeholder sizes) |
| `robodog/mujoco_sim/compare.py`, `scripts/compare_fixed_vs_adaptive.py` | Fixed vs adaptive gait on each terrain: results table and tilt plot |
| `robodog/mujoco_sim/record.py`, `scripts/record_gif.py`, `scripts/view_live.py` | GIF recorder and real-time interactive viewer for the simulation |
| `robodog/mujoco_sim/stability_breakdown.py`, `scripts/stability_breakdown.py` | Which stability metric drives the score on each terrain |
| `robodog/control/step_log.py` | One CSV row per control step (sensors, decisions, stability shares, joint targets); stdlib, for the Pi too |
| `robodog/mujoco_sim/walk_log.py`, `scripts/log_sim_walk.py` | Log a simulated walk to CSV, with the simulator's true tilt and position added |
| `config/robot.toml` | Every tunable value (no magic numbers in code) |

Hardware access sits behind small backend interfaces (`read_raw()`, `measure_echo_s()`,
a serial port object). The same control code runs against simulated backends now; the
MPU6050 driver (`read_raw()`) already fits that interface, and the HID servo backend
will plug in the same way.

**Conventions.** Body frame: +x forward, +y left, +z up. Roll is rotation about +x
(positive = left side up). Pitch is rotation about +y (positive = nose down, by the
right-hand rule).

## Key algorithms

**Pitch/roll (complementary filter).** A still accelerometer measures gravity:
`roll = atan2(ay, az)`, `pitch = atan2(-ax, sqrt(ay² + az²))`. That has no drift but is
thrown off by every footstep jolt. The gyro measures rotation rate, which follows fast
motion smoothly but drifts when added up over time. Each reading blends the two:
`angle = α · (previous angle + gyro rate · dt) + (1 − α) · accelerometer angle`, with
α = 0.98 (placeholder), so jolts barely move the estimate and drift is pulled back over
about a second at 50 Hz. Gyro x/y rates are used as roll/pitch rates, which holds for
small tilts. The filter starts from the accelerometer, and starts over after a failed
reading.

**IMU calibration.** On a level surface: gyro bias = mean gyro reading; orientation
offset = tilt of the mean gravity vector; noise = standard deviation. Validation then
checks that calibrated readings show near-zero gyro, level pitch/roll and noise below
thresholds. Limitation: from one pose, an x/y accelerometer bias cannot be told apart
from a tilted mounting; a multi-pose calibration is planned.

**Inverse kinematics.** Each physical leg is a hip + knee in one plane. The foot is at
distance `d = √(x² + z²)` from the hip, and the upper leg, lower leg and `d` form a
triangle: the law of cosines gives the knee bend, and the hip angle is the direction to
the foot plus the triangle's angle at the hip (`leg_ik_2dof`). The 3-joint reference
model adds a hip-abduction step first, then solves the same triangle; both share the
helper `_planar_ik`. Unreachable positions raise
an error instead of producing a bad angle. Forward kinematics is used in tests to
confirm IK round-trips.

**Trot gait.** Each leg cycles through stance (foot slides backward on the ground) and
swing (foot lifts on a half-sine arc). Diagonal legs move together.

**Stability score.** Over a 2 s window: RMS pitch, RMS roll, peak tilt, gyro variance and
acceleration variance. Each is divided by a reference "just acceptable" value and
weighted (weights sum to 1), so a score of 1.0 means "at the acceptable limit". The
reference values are placeholders until real walking data is recorded.

**Attitude feedback.** Two PID controllers turn measured roll and pitch into body
corrections. The derivative term uses the gyro rate directly instead of differentiating
noisy angles. Corrections are applied by lengthening and shortening individual legs:
`hip height = body_height + y_hip·sin(roll_corr) − x_hip·sin(pitch_corr)`.

**Obstacle response.** CAUTION shortens the stride. NEAR shortens it further, raises the
steps and slows the cycle. STOP brings the robot to a stand. Hysteresis prevents state
flicker. The sensor reports only one distance, so no obstacle shape is inferred.

## Safety design

- Joint targets outside configured limits are **rejected, never silently clamped**.
  A multi-joint command is all-or-nothing.
- Move time is stretched so no joint exceeds the configured speed.
- Emergency stop is latched until explicitly reset. It is triggered by excessive tilt,
  loss of IMU data, or repeated rejected commands.
- If IMU data is invalid, attitude corrections are disabled and ramp to zero instead of
  being applied blindly.
- Every gait parameter change is rate-limited. Stride shrinks faster than it grows.
- The ultrasonic hardware backend refuses to start until `echo_voltage_safe = true`
  confirms the HC-SR04's 5 V Echo signal reaches the Pi through the divider at ≤ 3.3 V.
- Before this branch drives physical servos: the robot lifted or the legs unloaded,
  small movements only, and the safe movement direction confirmed from the joint
  geometry.

## What the simulation shows, and what it does not

This branch has two simulations, and neither is the robot:

1. **Validation runner** (`tools/run_control_validation.py`): simulated sensors and a toy
   body model. It checks that the control code does what it was designed to do.
2. **MuJoCo physics model** (`robodog/mujoco_sim/`, next section): a physics simulation
   of a placeholder robot that the unchanged control loop walks on test terrains. It
   shows how the control ideas behave on a body with mass, contacts and torque-limited
   servos.

### Validation runner

The validation runner uses **simulated sensor input**: a seeded IMU with bias, noise and
mounting error; scripted roll and pitch disturbances; a scripted obstacle approach; and a
simulated LX-16A bus that decodes the same servo-level protocol bytes. It shows that the
software behaves as designed: calibration removes the simulated bias, corrections oppose
the disturbance, obstacle states progress with hysteresis, gait changes are smooth, and
joint commands pass through the safety layer.

The body's response comes from a **deliberately simple toy model**, not robot physics,
and placeholder leg dimensions.

### What neither simulation can show

- Whether adaptive control improves stability **on the real robot**. Only hardware
  experiments comparing fixed and adaptive gait can answer that.
- Real sensor behaviour: MPU6050 noise and vibration, HC-SR04 echoes off real surfaces.
- Real servo behaviour: LX-16A stiffness, backlash, deadband and timing on the bus.
- Timing on the Raspberry Pi 5.

## Physics simulation (MuJoCo), not hardware

Everything in this section is a simulation of a placeholder model, not a measurement
of the robot. Its masses, servo stiffness and friction are placeholders until the robot
is weighed and measured.

```bash
pip install -r requirements-sim.txt               # mujoco, matplotlib, imageio
python -m pytest                                  # includes the 39 MuJoCo tests
python scripts/compare_fixed_vs_adaptive.py       # results table + docs/sim/fixed_vs_adaptive.png
python scripts/record_gif.py --terrain ramp       # writes docs/sim/ramp.gif
python scripts/view_live.py --terrain bumps       # interactive window, real-time pace
python scripts/log_sim_walk.py --terrain ramp     # every control step -> data/runs/sim_ramp.csv
```

Without MuJoCo installed, the MuJoCo tests are skipped and the rest of the code is
unaffected; the Pi never needs it.

`log_sim_walk.py` writes one CSV row per control step: what the robot measured and
decided (the same columns `robodog/control/step_log.py` can log on the Pi) plus the
simulator's true pitch, roll and position, columns prefixed `sim_` because the robot
cannot know them. Runs go to `data/runs/`, which Git ignores.

In the MuJoCo model the unchanged control loop trots the robot for 5 s without an
emergency stop: worst body tilt about 7 deg, tilt estimate within about 4 deg of the
simulator's true tilt, about 0.4 m forward. This needed a softer placeholder servo
stiffness (4 N·m/rad): at 8 the simulated robot bounced off the ground, the IMU
rejected those free-fall readings and the 30 deg emergency stop tripped falsely.
The real servo stiffness has not been measured, so these are simulation results only.

Terrain runs (8 s each, simulation only, placeholder sizes): the robot trots across a
5 deg side slope, a 5 deg ramp and a row of 8 mm bumps without an emergency stop
(worst true tilt about 14 to 18 deg). On the ramp the IMU reads the nose-up tilt and
the adaptive controller pitches the body against it. Facing a wall it slows through
CAUTION and NEAR and stands about 15 cm in front of it (the STOP threshold).

Two findings from these runs:
- The obstacle response used to add 8 mm of step height when NEAR. In the model that
  made the trot rock sideways until the 30 deg tilt stop fired, so the placeholder is
  now 0. The simulated trot is only stable close to the base gait: a 29 mm step, or a
  1.0 s cycle at full stride, also tips it over sideways.
- On an 8 deg ramp the robot stalls about 13 cm up the incline, so the ramp terrain uses
  5 deg.

### Watching the simulation

Renders of the placeholder MuJoCo model driven by the unchanged control loop (adaptive
gait, 5 s each). These are simulations, not footage of the robot.

| Flat | Side slope 5 deg |
|---|---|
| ![Simulated trot on flat ground](docs/sim/flat.gif) | ![Simulated trot on a 5 deg side slope](docs/sim/side_slope.gif) |

### Fixed vs adaptive gait (simulation only)

`python scripts/compare_fixed_vs_adaptive.py` walks each terrain for 8 s in four modes.
*Fixed* switches adaptation off in a copy of the config (always the base gait, no body
correction); the safety stops stay on in every mode. The two middle modes separate the
adaptive controller's two effects: the shorter stride (the placeholder stability
references report UNSTABLE while walking, which halves the stride) and the body
correction (roll and pitch PIDs).

| Terrain | Fixed | Fixed, half stride | Adaptive, no body correction | Adaptive |
|---|---|---|---|---|
| Flat | e-stop after 1.4 s | 8.4 / 13.9 / 0.42 | 3.8 / 9.2 / 0.46 | 3.3 / 7.2 / 0.66 |
| Side slope 5 deg | e-stop after 0.7 s | 11.6 / 21.7 / 0.53 | 10.2 / 21.9 / 0.54 | 7.4 / 14.2 / 0.48 |
| Ramp 5 deg | e-stop after 2.2 s | 9.8 / 16.4 / 0.26 | 8.9 / 17.2 / 0.22 | 8.2 / 14.4 / 0.42 |
| Bumps 8 mm | 10.0 / 21.7 / 0.47 | 7.6 / 15.0 / 0.32 | 7.7 / 18.8 / 0.30 | 8.0 / 18.2 / 0.34 |

Cells: RMS tilt (deg) / peak tilt (deg) / distance (m), true values from the simulator.

![Fixed vs adaptive tilt, MuJoCo simulation](docs/sim/fixed_vs_adaptive.png)

What this shows, in this model only:
- At the full 60 mm base stride the fixed gait tips past the 30 deg emergency stop on
  flat ground, the side slope and the ramp. Halving the stride alone prevents that, so
  most of the adaptive gait's advantage here comes from walking with a shorter stride.
- Body correction lowers the RMS tilt further on the side slope (10.2 to 7.4 deg) and
  the peak tilt on flat, slope and ramp. On bumps it makes no clear difference.
- The physics are placeholders and the stride reduction comes from placeholder
  stability references, so none of this predicts the real robot.

### What drives the stability score (simulation only)

The stability score is the sum of five terms, one per metric (weight × metric ÷
reference). `python scripts/stability_breakdown.py` walks each terrain for 8 s with
the config as it is and averages each term over the walk:

| Terrain | RMS pitch | RMS roll | Peak tilt | Gyro variance | Accel variance | Score | Time UNSTABLE |
|---|---|---|---|---|---|---|---|
| Flat | 0.07 | 0.14 | 0.11 | 1.60 | 0.23 | 2.14 | 100% |
| Side slope 5 deg | 0.09 | 0.29 | 0.22 | 2.90 | 0.30 | 3.80 | 100% |
| Ramp 5 deg | 0.09 | 0.27 | 0.18 | 2.78 | 0.26 | 3.57 | 100% |
| Bumps 8 mm | 0.08 | 0.28 | 0.23 | 3.03 | 0.24 | 3.86 | 100% |

UNSTABLE starts at a score of 1.0. In this model the gyro variance term (how fast the
body rocks) is about three quarters of the score on every terrain, which is why the
monitor reports UNSTABLE the whole time and the adaptive gait walks at half stride.
Without it the other four terms add up to 0.5 to 0.9, in the MARGINAL band.
The 400 (deg/s)² gyro reference is a placeholder. Its real value has to come from
walking data on the robot, and in this model the half stride it triggers is what stops
the trot from tipping over, so it is left unchanged.

## Hardware notes

| Component | Details |
|---|---|
| Raspberry Pi 5 | Main computer |
| LX-16A bus servos ×9 | Hip + knee on each leg (IDs FL 1/2, FR 3/4, RL 5/6, RR 7/8), head 9 |
| Hiwonder bus servo controller | USB HID device used on the robot; driver and tests on `main` |
| Hiwonder BusLinker | USB-serial adapter, used for servo ID setup |
| MPU6050 (GY-521) | I²C on GPIO2/3, 3.3 V; driver written (`robodog/sensors/mpu6050.py`), not yet run on the chip |
| HC-SR04 | Trig on GPIO23; Echo on GPIO24 through a 1 kΩ / 2 kΩ divider (5 V → 3.3 V) |
| Power | 2S LiPo for the servos; a 5 V UBEC for the Pi (see the power plan on `main`) |

Full wiring, Pi pin map and parts list: [`docs/wiring-map.html` on `main`](https://github.com/Arnav-Katewale/Ard/blob/main/docs/wiring-map.html).

On the Raspberry Pi, `pip install -r requirements-pi.txt` installs this branch's
hardware libraries (pyserial, lgpio, smbus2).

Mechanical reference files:
- `Lewansoul lx-16a BUS Servo CAD file/`: LX-16A servo models, tracked in this repository.
- Raspberry Pi 5 CAD reference files are used locally for mechanical layout but are
  **not included in the repository** (third-party material, ~130 MB).

## Limitations

- This branch's control software has not been run on the physical robot. Its dimensions,
  limits, gains and thresholds are placeholders.
- Leg dimensions, joint limits and servo directions are placeholders until measured on
  the robot (see "Software model vs. the physical robot").
- The pitch/roll filter weight is a placeholder; it has only been checked in simulation.
- In the MuJoCo model the trot only stays upright close to the base gait parameters, and
  it cannot climb an 8 deg ramp. Both are simulation findings with placeholder physics.
- The control loop is single-threaded. Its timing and jitter on the Pi 5 have not been
  measured, and no real-time guarantees are claimed.
- Neither simulation predicts the real robot's performance: the validation runner uses a
  toy body model to exercise code paths, and the MuJoCo model's physics are placeholders.
