# Spidey Sense radar requirements study

## 1. Executive summary

This study implements a reproducible MATLAB/Simulink model of the Spidey Sense collision-warning chain. It preserves the firmware convention `+X = right`, `+Y = forward`, and `bearing = atan2(X,Y)`. The collision predictor uses the firmware's TCPA, CPA, closing-speed, horizon, and clearance equations.

The executed study contains 15 principal scenarios, 1,543 baseline/sweep/candidate trials, and 80 dedicated target-capacity trials. The preliminary engineering objective was at least 1 second of warning lead time in 95% of simulated collision trials. This is an assumed design objective, not a safety standard.

The baseline 8 m, 120 degree, 20 Hz configuration delivered timely warnings in 9 of 10 principal collision scenarios. The 8 m baseline was late in the 8 m/s high-closing-speed case, with 0.72 s lead time. The only shortlisted configuration that met the preliminary objective in all 72 of its collision Monte Carlo trials used 12 m range, 150 degree FOV, 50 Hz measurements, 0.05 m range error, 1 degree angular error, 99% detection probability, and 0.04 s radar latency. It also produced an unacceptable 73.3 warning events/minute in the simulated non-collision trials. These results support a capability target; they do not validate the warning algorithm or justify buying a specific module.

The current evidence supports a next experimental radar target of approximately 12 m usable human/cyclist range, at least 120 degrees horizontal coverage with 150 degrees preferred for side approaches, 50 Hz measurement output for the modeled 8 m/s envelope, no worse than 0.10 m one-sigma range error, no worse than 3 degrees one-sigma angular error, at least three simultaneous real targets, target timestamps, and bounded end-to-end latency. Physical trials must determine whether these values are achievable on the wearable and whether false warnings can be reduced.

## 2. Simulated collision scenarios

The catalog contains:

1. Person walking toward a stationary wearer at 1.5 m/s.
2. Person running toward the wearer at 3.2 m/s.
3. Cyclist approaching at 6.0 m/s.
4. Person passing 1.6 m outside the centerline.
5. Person crossing 3 m in front.
6. Wearer walking at 1.4 m/s toward a stationary obstacle.
7. Rotating wearer with a stationary target.
8. Diagonal approach from the left.
9. Diagonal approach from the right.
10. Rear approach with explicit rear/360-degree sensor coverage.
11. Three simultaneous approaching targets.
12. Noisy, intermittent measurements.
13. Two crossing targets.
14. A target that stops and reverses direction.
15. An 8 m/s high-closing-speed approach.

Targets continue through the modeled clearance boundary where applicable. Ground-truth boundary time is the first time any target is within the configured 0.80 m warning clearance.

## 3. Assumptions and limitations

- Target motion is planar and piecewise constant velocity. The model does not include elevation, radar cross-section, multipath, body shadowing, fabric motion, antenna pattern ripple, or RF interference.
- The sensor model produces noisy range, bearing, and radial-velocity measurements. It never supplies perfect Cartesian target velocity to the tracker.
- The installed products were MATLAB and Simulink only. Radar Toolbox, Sensor Fusion and Tracking Toolbox, Stateflow, and Simulink Test were not available. The implementation therefore uses a documented base MATLAB/Simulink sensor and alpha-beta tracker.
- Detection probability and measurement errors are assumed inputs, not measurements of the RD-03D.
- Radar cannot infer damaging force without object mass and material. Risk classes describe geometric collision risk.
- Rear results require rear sensor coverage. A rear motor does not give a single forward radar rear visibility.
- False-warning rate counts warning-event rising edges. Noise can repeatedly toggle a warning and inflate this metric; this exposes a controller/tuning problem rather than measuring only radar false detections.
- A six-axis IMU cannot provide stable absolute translation from acceleration integration over practical wearable durations. Gyro yaw-rate correction is modeled, while reliable translational ego motion requires an external velocity reference, stationary-scene estimation, visual/odometric aid, or another constrained estimator.

## 4. Experimental methodology

The simulator executes at a 50 Hz ESP32 algorithm rate. Radar measurement rate is independently configurable. Each sensor frame applies range/FOV gates, detection probability, frame loss, capacity truncation, false alarms, range/angle/radial-velocity noise, and delivery latency. Measurements enter a gated nearest-neighbor alpha-beta tracker with confirmation, confidence, prediction during gaps, and stale-track expiration. Target IDs are retained only for scoring and are not used for association.

The parameter study varies one radar characteristic at a time across eight representative scenarios with three seeds per point. A focused FOV/angular-error interaction covers the two diagonal side approaches. Four shortlisted configurations use eight seeds across 11 scenarios. Seeds and configurations are stored in `spideysense_study.mat` and trial rows are in `experiment_trials.csv`.

## 5. Parameter sweep results

| Parameter | Weak point | Strong point | Evidence from executed trials |
|---|---:|---:|---|
| Maximum range | 2 m | 12 m | Timely fraction increased from 0% to 100%; mean lead increased from 0.53 s to 2.30 s. |
| Horizontal FOV | 60 deg | 180 deg | 60 deg missed 28.6% and achieved 61.9% timely; the side-approach interaction missed all trials at 60 deg. |
| Measurement rate | 5 Hz | 50 Hz | Timely fraction increased from 85.7% to 100%; mean lead increased from 2.13 s to 2.88 s. |
| Range error sigma | 0.05 m | 0.50 m | Tracking RMSE increased from 0.393 m to 0.734 m; false warnings increased from 34.3 to 80.0/min. |
| Angular error sigma | 1 deg | 10 deg | Tracking RMSE increased from 0.323 m to 1.059 m and velocity RMSE from 0.649 to 2.213 m/s. |
| Detection probability | 70% | 99% | Timely fractions were 85.7% and 95.2%, respectively, with three seeds per point. |
| Radar latency | 0.02 s | 0.40 s | Mean lead fell from 2.37 s to 1.87 s. |

The 100 Hz case underperformed 50 Hz because the alpha-beta gains were not retuned for the shorter sample interval; velocity noise increased. The finding supports 50 Hz for this implementation and shows that rate cannot be specified independently of tracker tuning.

## 6. Quantitative performance tables

### Principal collision scenarios

| Scenario | Warning lead (s) | Timely for 1 s objective | Direction correct |
|---|---:|---:|---:|
| Walking approach | 2.48 | Yes | Yes |
| Running approach | 1.72 | Yes | Yes |
| Cyclist, 6 m/s | 1.02 | Yes | Yes |
| Wearer to obstacle | 1.92 | Yes | Yes |
| Left approach | 2.56 | Yes | Yes |
| Right approach | 2.46 | Yes | No in this seeded boundary case |
| Rear approach with rear coverage | 2.16 | Yes | Yes |
| Multiple targets | 2.52 | Yes | Yes |
| Noisy/intermittent | 3.04 | Yes; early noisy warning | Yes |
| High closing speed, 8 m/s | 0.72 | No | Yes |

### Candidate configurations

| Candidate | Mean lead (s) | Timely fraction | Tracking RMSE (m) | False warnings/min |
|---|---:|---:|---:|---:|
| Low power: 5 m, 90 deg, 10 Hz | 1.35 | 66.7% | 0.678 | 9.3 |
| Balanced: 8 m, 120 deg, 20 Hz | 2.16 | 81.9% | 0.425 | 27.3 |
| Wide: 8 m, 150 deg, 20 Hz | 2.08 | 81.9% | 0.463 | 35.1 |
| High performance: 12 m, 150 deg, 50 Hz | 2.88 | 100% | 0.235 | 73.3 |

The high-performance candidate's high-speed scenario mean lead was 1.24 s with no late trials. The balanced candidate averaged 0.64 s and was late in every high-speed trial.

## 7. Recommended detection range

Specify **12 m usable detection and tracking range for representative people and cyclists**, subject to physical validation. The 12 m OAT point achieved 100% timely warnings in its limited collision set, while 8 m failed the high-speed objective. Range must mean usable detection with stated probability and accuracy, rather than an unqualified maximum marketing distance.

## 8. Recommended horizontal field of view

Specify **at least 120 degrees**, with **150 degrees preferred** for side approaches. The 60 degree interaction missed both diagonal approach classes. A single 180 degree forward plane still does not cover the rear hemisphere; rear warnings require a rear sensor or validated 360-degree architecture. Wide FOV may reduce angular performance and increase clutter, which requires bench testing.

## 9. Recommended update frequency

Specify **50 Hz measurement output** for the modeled speed envelope. This is the rate of delivered target measurements, not the radar's internal chirp repetition frequency and not the ESP32 loop rate. A 20 Hz output may be acceptable for slower envelopes, but it missed the 1 s objective in all 8 m/s balanced-candidate trials.

## 10. Recommended range and angular performance

- Target **range error sigma no worse than 0.10 m** after calibration.
- Target **angular error sigma no worse than 3 degrees** over the required FOV.
- Radial-velocity error was modeled at 0.15 m/s; require timestamped radial velocity with a documented sign convention and validate a target near **0.15 m/s one-sigma error** as an initial goal.
- **Angular accuracy is not angular resolution.** This simulation varies bearing error for individual detections. It does not establish the minimum angular separation at which two equal-range targets remain distinguishable. Physical multi-person tests must set an angular-resolution requirement.
- **Range accuracy is not range resolution.** The UART field called `resolutionMm` in the firmware is preserved as metadata and must not be interpreted as target range.

## 11. Required multi-target capacity

The dedicated three-target study with 0.3 false detections/s produced mean truth-track coverage of 43.9% at capacity 1, 91.2% at capacity 3, 91.1% at capacity 5, and 91.2% at capacity 10. Require **at least three simultaneous real targets** for the defined scenario. A five-target output is a reasonable integration margin for clutter and future scenarios, but this simulation did not demonstrate a coverage benefit above three.

## 12. Data interface requirements

The radar interface should provide:

- Monotonic sensor or host timestamps and frame sequence numbers.
- Range and bearing, or calibrated `X/Y` with an explicit coordinate convention.
- Radial velocity with documented sign, units, and ambiguity limits.
- Per-detection validity/quality and a way to distinguish an empty valid frame from a lost or stale frame.
- At least the required simultaneous target capacity without relying on stable slot IDs.
- Measured end-to-end latency and update rate. The initial target is radar latency no greater than about 0.05 s and combined radar plus haptic command latency near 0.10 s.
- A replayable UART/CSV log containing timestamps, positions, and reported radial velocity.

## 13. Motion compensation requirements

Mount the MPU-6050 rigidly to the radar, calibrate axis alignment and gyro sign, timestamp both streams, and compensate frame rotation at the radar measurement time. The model implements the same yaw correction as the C++ predictor. It also records ideal ego motion as a best-case reference and injects gyro bias/noise for a realistic comparison.

Translation is different: wearer forward/lateral motion is part of collision-relative velocity and must remain in the collision calculation. Estimating environmental target velocity requires wearer translational velocity from stationary-scene radar returns, gait-constrained estimation, vision, odometry, GNSS where applicable, or another external reference. Free integration of six-axis IMU acceleration is insufficient.

## 14. Hardware trade-offs

Longer range, wider FOV, higher output rate, better angular accuracy, and more target slots can increase antenna/aperture size, processing load, interface bandwidth, power, heat, and cost. A neck-worn module also has strict mass and placement constraints. The study intentionally derives technical targets independently of the preferred sub-$150 price. No commercial radar is recommended here because manufacturer specifications and wearable performance have not yet been verified against these requirements.

## 15. Remaining unknowns and physical validation

1. RD-03D coordinate signs and radial-velocity sign on the actual mounting.
2. Human/cyclist detection probability and error distributions versus angle, range, clothing, and body orientation.
3. Multipath and self-motion artifacts caused by the neck warmer and nearby body.
4. Timestamp accuracy, UART latency, burst behavior, and frame-loss modes.
5. Two-target angular resolution and identity stability through crossings.
6. False-warning reduction using confirmation, hysteresis, track quality, and better data association.
7. Gyro alignment, bias, vibration sensitivity, and radar/IMU time synchronization.
8. Power, thermal behavior, antenna placement, and comfort.
9. Real reaction-time requirements and human-factors validation. The 1 s objective is preliminary.

## 16. Recommended next experimental radar characteristics

Evaluate modules or configurations that can demonstrate approximately 12 m usable person/cyclist tracking, 120-150 degree horizontal coverage, 50 Hz timestamped measurement output, <=0.10 m range-error sigma, <=3 degree angular-error sigma, timestamped radial velocity near the 0.15 m/s error goal, and at least three real simultaneous targets. Prefer access to raw range/bearing/quality measurements and explicit empty-frame versus stale-frame semantics.

The next bench campaign should collect synchronized radar, reference trajectory, and IMU data for head-on, pass-by, side, rear-with-rear-sensor, crossing-target, rotating-wearer, and walking-to-obstacle cases. Replay those logs through `spideyReplayRD03D.m`, retune the tracker, and repeat the study before selecting hardware.

## Firmware consistency and discrepancies

The MATLAB predictor matches `CollisionPredictor.cpp` thresholds and equations, direction quadrants, clockwise-positive yaw correction, and stale-data policy. The MATLAB tracker is intentionally more capable: it uses alpha-beta prediction, confidence, configurable capacity, latency queues, missed frames, false alarms, and optional radial-Doppler blending. The firmware uses three slots, greedy nearest-neighbor association, finite-difference velocity smoothing, and stores radial velocity only for diagnostics. These differences are explicit; they must be reconciled before porting tuned parameters to the ESP32.
