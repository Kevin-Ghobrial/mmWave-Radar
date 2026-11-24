# ESP32 implementation plan for the optimized pipeline

## Recommended embedded algorithm

Port Variant D as fixed-capacity C++ modules:

1. Parse each RD-03D frame and timestamp it on receipt.
2. Convert millimeters and centimeters/second to SI units while preserving `+X = right`, `+Y = forward`, and `atan2(X,Y)` bearing.
3. Run a constant-velocity Kalman track predict/update with gated greedy association.
4. Update radial velocity as a one-dimensional measurement after validating its sign and scale.
5. Require four associated hits before collision evaluation; decay confidence and expire stale tracks.
6. Compute range, relative closing speed, TCPA, CPA, CPA uncertainty bound, and consistency count.
7. Feed the strongest valid threat into the persistent decision state machine.
8. Emit a new haptic activation only for a newly confirmed or materially escalated threat.
9. Log predictor, decision, and event states separately.

Do not copy the optimized numeric thresholds into firmware until bench logs establish the RD-03D error, latency, and radial-velocity characteristics.

## Complexity and memory

For `T` active tracks and `D` detections, prediction/update is linear and pair construction is `O(TD)`. Sorting at most `T*D` gated pairs is `O(TD log(TD))`. The RD-03D exposes at most three target slots, and the simulation's design cap is ten, so exhaustive pair formation is bounded and small.

A straightforward single-precision track needs 16 bytes for the four-state vector, 64 bytes for a full 4x4 covariance, and roughly 40 bytes for identifiers, timestamps, confidence, and counters. Ten tracks need about 1.2 kB. A 100-pair association array is about 1.2-1.6 kB. Fixed scratch matrices, haptic state, and logs bring expected working memory to roughly 4-8 kB, excluding serial buffers and program code. With the RD-03D's three-slot limit, the normal working set is smaller.

Use fixed-size arrays, avoid heap allocation, store covariance symmetrically if memory is tight, compute the 2x2 innovation inverse explicitly, and keep one reusable scratch buffer. Single precision is adequate for the modeled meter/second ranges.

MATLAB measured Variant D at 0.187 ms per 20 ms simulation step on the development Mac. This is not an ESP32 benchmark. The bounded matrix sizes and three detections make a 50 Hz task plausible, but cycle time must be measured on the actual Arduino-ESP32 3.3.6 build with UART and I2C activity enabled.

## Firmware mapping

| MATLAB function/state | Proposed C++ unit |
|---|---|
| Kalman predict/update and association | `KalmanTargetTracker` replacing or extending `TargetTracker` |
| Robust CPA evaluation | `CollisionPredictorV2` alongside the current predictor during validation |
| Persistent threat state | `ThreatDecision` |
| Cooldown, pulse, direction outputs | `HapticController` |
| Trial trace fields | Optional CSV/serial diagnostic logger |

Keep the existing `CollisionPredictor` available as an A/B reference. Add host-side unit tests using saved Phase 2 deterministic traces before enabling physical motors. Compare C++ output sample-by-sample against exported MATLAB vectors with tolerances for single precision.

## RD-03D interface comparison

The existing parser provides up to three target slots with signed `xMm`, `yMm`, signed `radialVelocityCms`, and `resolutionMm`. The firmware correctly documents `resolutionMm` as a radar-reported field rather than target range. Current tracking estimates Cartesian velocity from associated frames and retains radial velocity mainly for diagnostics.

Variant D assumes timestamps, position, and usable radial velocity with known sign. The RD-03D packet does not provide covariance, detection quality, persistent identity, or an explicit measurement timestamp. The ESP32 must timestamp a complete valid frame. Empty valid frames must remain distinct from stale/no-UART state. The radial-velocity sign convention must be verified with controlled approach/recede tests before enabling its Kalman update.

The module's three-target ceiling is adequate for the Phase 1 three-target scenario but provides no margin for correlated clutter. Software cannot recover targets that the sensor does not output, rear threats outside coverage, missing angular information, or targets suppressed by the radar's internal firmware.

## Motion compensation

Use MPU-6050 gyro data for short-term yaw-rate compensation after bias calibration and timestamp alignment. Do not derive wearer translation solely by integrating accelerometer data. Translation needs an external constraint such as step/velocity estimation, radar static-scene ego-motion, a paired phone estimate, wheel/foot contact information, or another ranging source. Until then, lower confidence during significant unmodeled wearer acceleration and expose the state as uncertain.

## Recommended schedule

Run radar parsing at frame arrival and the tracking/prediction/decision task at 50 Hz. Haptic pulse timing can use a nonblocking millisecond scheduler. If the radar output is slower than 50 Hz, prediction may execute at 50 Hz but must use the actual measurement timestamp and covariance growth; it must not treat repeated state predictions as new measurements.

## Validation gates before deployment

1. Replay recorded UART logs through MATLAB and C++ with matching outputs.
2. Measure radial-velocity sign, quantization, bias, and latency for approach/recede motions.
3. Benchmark worst-case three-track runtime and memory on the target ESP32.
4. Test crossing targets, frame loss, stale UART, wraparound, and malformed frames.
5. Measure false activations with the motors disabled in representative indoor/outdoor motion.
6. Validate front/right/rear/left coverage with the intended sensor arrangement.
7. Enable physical haptics only after decision logs show acceptable nuisance and late-warning behavior.

## Hardware limitations software cannot resolve

- A forward sensor cannot support rear detection.
- Three reported slots cap observable simultaneous targets.
- Unreported or internally filtered detections cannot be reconstructed.
- Unknown antenna pattern and multipath behavior require physical measurement.
- A six-axis IMU does not provide reliable absolute translation.
- Marketing maximum range does not establish usable human/cyclist tracking range, accuracy, update rate, or latency.
