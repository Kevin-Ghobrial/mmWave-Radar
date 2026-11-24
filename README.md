# mmWave Radar — Neck-Warmer Collision-Awareness Prototype

Arduino ESP32 project using the Ai-Thinker RD-03D V2. The current development stage separates radar packet decoding, target tracking, collision prediction, and haptic decision proposals.

> Experimental research prototype only. It is not a certified collision-prevention device and must not be relied on for personal safety.

## Current architecture

- `RadarProtocol.{h,cpp}`: RD-03D UART framing and three-target decoding.
- `TargetTracker.{h,cpp}`: experimental nearest-neighbour association and position-derived velocity.
- `CollisionPredictor.{h,cpp}`: time-to-closest-approach (TCPA), closest point of approach (CPA), and configurable risk bands.
- `HapticController.{h,cpp}`: converts a risk estimate into a directional haptic proposal.
- `mmWave_Radar.ino`: coordinates radar parsing, tracking, collision prediction, and the first physical haptic output. The front DRV2605L on TCA9548A channel 0 is activated once per front-threat event; it rearms after 1 second without a front threat.

## Hardware and mounting

Board: ESP32 Dev Module, Arduino-ESP32 core 3.x.

### Front haptic motor (first integrated channel)

Install the **Adafruit DRV2605 Library** in Arduino IDE. The first motor is connected to one Adafruit DRV2605L breakout (#2305) through TCA9548A channel 0. The TCA9548A default address is `0x70`; the DRV2605L address is `0x5A` on each downstream channel.

| ESP32 | TCA9548A / haptic wiring |
|---|---|
| 3V3 | TCA9548A VIN and DRV2605L VIN (for this single-motor bench test) |
| GND | TCA9548A GND and DRV2605L GND (common ground) |
| GPIO21 | TCA9548A SDA |
| GPIO22 | TCA9548A SCL |
| TCA9548A SD0 | Front DRV2605L SDA |
| TCA9548A SC0 | Front DRV2605L SCL |

Connect the motor to the DRV2605L motor output pads, not to the ESP32 or multiplexer. Do not assume the ESP32 3.3V regulator can power four motors plus all breakouts; size a suitable regulated supply before adding the remaining three motor channels. Keep all grounds common.


| RD-03D V2 | ESP32 |
|---|---|
| 5V | Stable 5V supply |
| GND | Common GND |
| TX | GPIO16 (RX2) |
| RX | GPIO17 (TX2) |

Radar UART: 256000 baud. USB Serial Monitor: 115200 baud.

For the neck-warmer prototype, mount the radar on a rigid front-facing panel. Mount a future IMU on the same rigid panel, close to the radar, so the relative orientation is fixed. Soft fabric movement and cable strain can create additional sensor motion; secure the module mechanically and calibrate its orientation.

## Collision prediction

For target relative position `r=(x,y)` and relative velocity `v=(vx,vy)`:

`tCPA = -(r dot v) / (v dot v)`

The predicted closest distance is `|r + v*tCPA|`. The prototype only assigns risk when the target is closing and its predicted closest distance falls within configured clearance thresholds and prediction horizon.

The initial coordinate convention follows the existing sketch: +X is right, +Y is forward, and bearing is `atan2(X,Y)`. Confirm this physically before connecting motors.

Risk values are geometric heuristics, not estimates of impact force or injury severity. Radar alone does not determine object mass, material, or damaging force.

## MATLAB/Simulink research: radar specifications and algorithm improvements

**Two completed local simulation phases** explore what radar capabilities Spidey Sense needs and how to warn on *collision trajectories*, not merely nearby or fast-moving objects. The complete interpretation, assumptions and results are in [the Phase 1–2 research summary](docs/Simulink_Research_Phase1_Phase2.md).

- **Phase 1 — radar requirements:** 1,623 simulated trials, 11/11 tests passed. The tested **12 m / 150° / 50 Hz** candidate met the >=1 s warning-lead objective in 72/72 collision trials (mean **2.88 s**), but produced **73.3 false haptic warnings/min** on that phase's non-collision scenarios.
- **Phase 2 — improved algorithm:** 1,368 further experiments across 24 scenarios; 13/13 automated tests passed. Against an *equivalent Phase 2 baseline*, false haptic warnings dropped **64.68 → 3.04 per minute (95.3% reduction)**, while timely collision warnings went **100% → 98.08%**, with **0 missed** modeled collisions and mean warning lead **2.75 → 2.17 s**.
- **What changed:** a four-state constant-velocity **Kalman filter**, innovation-gated track association, Doppler-assisted velocity updates, four-hit track confirmation, covariance/confidence checks, uncertain CPA predictions, trajectory consistency, threat hysteresis, and cooldown/duplicate-alert suppression.
- **Core decision:** verify an approaching, confidently tracked target has a predicted closest approach inside the user's collision corridor soon enough to matter; then vibrate the appropriate **front/right/rear/left** motor only if that direction is actually observed. A passing target should not warn simply because it is nearby.
- **Remaining issue:** 3.04 simulated false warnings/min is still excessive; severe dropouts caused two late alerts (0.66 s and 0.70 s lead). Simulation-derived specifications are research targets, **not measured RD-03D performance**.

**Implementation status:** These optimization results are from local MATLAB/Simulink work and **are not yet implemented in the ESP32 firmware**. The full `.slx` model, experiments, generated figures and CSV/MAT datasets remain on the development Mac pending a separate Git upload. Research hardware is not a certified safety device.

## Important limitations

1. **IMU compensation is not connected.** The predictor has an optional yaw-rate input, but the application passes it as invalid. Do not enable it until the IMU model, axis, sign, sample timing, and mounting calibration are confirmed.
2. **Translation compensation is not implemented.** An IMU gyroscope can estimate rotation rate; accelerometer integration alone drifts and is not a robust walking-translation estimate. Stationary environmental returns or another motion reference may be needed.
3. **Single forward radar cannot observe behind the wearer.** A rear motor can only be meaningfully used with rear sensor coverage or a validated broader field of view. A rear direction label is not proof of rear detection.
4. **Target tracking is experimental.** Greedy nearest-neighbour association tolerates simple slot reordering but may swap identities when targets cross.
5. **Radar radial-velocity sign and X/Y sign conventions need bench validation.** The radial velocity is logged but not used by the collision predictor.
6. **Only the front motor is physically enabled.** The other three haptic controllers/motors are not integrated yet. The front motor fires once when a front-facing risk estimate becomes active and rearms after 1 second without a front threat.
7. **IMU compensation remains disabled.** The MPU-6050 is not yet read by this sketch.
8. **Stale radar means UNKNOWN**, never “clear.”

## Build and upload

Open `mmWave_Radar/mmWave_Radar.ino` in Arduino IDE. Keep all the `.h` and `.cpp` files in the same sketch folder. Select the ESP32 Dev Module, compile, and upload. Open Serial Monitor at 115200 baud.

The serial output reports target positions, estimated velocities, range, TCPA, CPA distance, closing speed, risk, direction, haptic readiness, and motor trigger/stop events. Prediction remains unavailable until a target is matched across sufficiently separated frames. The motor output uses a non-blocking pulse timer so the radar UART parser can continue running while the motor vibrates.

## Host-side tests

The tests require a C++ compiler and do not require ESP32 hardware:

```sh
g++ -std=c++11 -Wall -Wextra -pedantic \
  -I mmWave_Radar \
  tests/test_collision_predictor.cpp \
  mmWave_Radar/CollisionPredictor.cpp \
  mmWave_Radar/TargetTracker.cpp \
  -o test_collision_predictor
./test_collision_predictor
```

## Diagnostics

The separate raw UART logger remains under `diagnostics/RD03D_Raw_UART_Logger/`. It captures processed RD-03D UART packets, not raw RF/IQ radar samples.
