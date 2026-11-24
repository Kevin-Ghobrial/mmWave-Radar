# Spidey Sense — Radar Specification and Algorithm Optimization Research

> **Status:** MATLAB/Simulink simulation results reported from local Codex runs (November 2026). The numerical findings below are simulation outcomes, **not** physical RD-03D measurements, certified safety performance, or a firmware deployment. The generated `.slx`, scripts, figures, and raw experiment data remain on the developer's Mac until uploaded to this repository.

## Objective and collision rule

Spidey Sense is an experimental neck-worn radar-based directional collision-warning system. It should warn **only when a tracked target is approaching on a path that could intersect the wearer's collision corridor within a useful response horizon**. Mere proximity or a high speed alone does not qualify as a threat.

For relative position `r = [x, y]` and relative velocity `v = [vx, vy]`, a constant-velocity baseline computes:

```text
closing_speed = -(r · v) / ||r||
t_CPA         = -(r · v) / (v · v)
d_CPA         = ||r + v * t_CPA||
```

An initial threat candidate requires a valid/confident track, positive relative closing speed, `0 < t_CPA <= warning_horizon`, and `d_CPA` within a configurable wearer collision corridor. The optimized algorithm additionally evaluates uncertainty, Doppler consistency, persistence, and alert state before issuing a haptic command. Output direction selects front/right/rear/left based on relative bearing **only where sensor coverage exists**.

A stationary wall can be hazardous if the wearer moves toward it; wearer ego-motion must be modeled rather than requiring the wall's world-frame velocity to be nonzero. Radar does not directly measure object mass, damage force, or injury likelihood.

## Phase 1: Radar capability specification study

Local Codex run reported MATLAB **R2026b Update 1 (26.2)** with base MATLAB/Simulink and the official MATLAB MCP Server + Simulink Agentic Toolkit. Specialized radar/tracking toolboxes were unavailable; a configurable base MATLAB/Simulink fallback was implemented.

| Phase 1 study item | Reported result |
|---|---:|
| Principal scenarios | 15 |
| Specification/candidate trials | 1,543 |
| Additional capacity trials | 80 |
| Total trials | **1,623** |
| Automated tests | **11/11 passed** |
| Simulink model checks | 0 errors / 0 warnings |
| Simulink model reopen and rerun | Passed |

The `8 m / 120° / 20 Hz` baseline achieved timely warnings in 9 of 10 principal collision scenarios; it provided only **0.72 s** lead for the modeled 8 m/s approach.

The `12 m / 150° / 50 Hz` candidate met the preliminary >=1 s warning objective in **72/72 simulated collision trials**, with mean lead **2.88 s**, but also generated **73.3 false haptic events/min** in the non-collision scenario mix. Thus, good lead time alone did not make it a usable wearable algorithm.

Other findings:

- The tested **60° FOV** missed all focused diagonal side-approach trials.
- Tracking position RMSE rose from **0.323 m** at 1° assumed angular error to **1.059 m** at 10°.
- Three-target truth coverage rose from **43.9%** with one reporting slot to **91.2%** with three. More slots offered no material advantage in that particular scene.

**Preliminary *simulated* capability targets (not measured RD-03D specifications):** approximately 12 m usable person/cyclist range, 120° minimum (preferably 150°) horizontal coverage, 50 Hz timestamped measurements, <=0.10 m range error standard deviation, <=3° angular error standard deviation, at least 3 simultaneous targets, ~<=50 ms radar measurement latency, and ~100 ms combined radar-to-haptic-command latency.

## Phase 2: Reduce false alerts without masking real threats

The optimized pipeline was evaluated on a broader, comparable Phase 2 scenario mix. The original **A** and optimized **D** figures in the same table *are directly comparable*; the historical Phase 1 73.3/min figure is not, because its scenario mix differed.

| Metric | Original A | Optimized D |
|---|---:|---:|
| False haptic warnings/min | 64.68 | **3.04** |
| Predictor false transitions/min | 64.68 | **5.80** |
| Timely collision warnings | 100% | **98.08%** |
| Missed collision warnings | 0% | **0%** |
| Mean warning lead | 2.75 s | **2.17 s** |
| Direction accuracy | 94.87% | **95.52%** |
| Tracking position RMSE | 0.213 m | **0.140 m** |
| Velocity RMSE | 1.409 m/s | **0.422 m/s** |
| Processing time/step on Mac | 0.121 ms | **0.187 ms** |

Compared against the expanded Phase 2 baseline, the optimized haptic warning count fell by **95.3%**. This came at the cost of **0.58 s** of average warning lead time and **1.92 percentage points** of timely warning rate. There were no missed simulated collisions, but two severe-dropout head-on trials were late (**0.66 s** and **0.70 s** warning lead).

Phase 2 study coverage: **24 scenarios** (15 prior + 9 new challenges), **240 tuning trials**, **768 main evaluation trials**, **360 radar-stress trials**, totaling **1,368 Phase 2 experiments**. Reported automated regressions: **13/13 passed**; 11 figures exported; model regenerated, reopened, checked, and simulated without errors/warnings.

### Algorithm improvements: A → D

| Stage | Original baseline | Optimized simulation pipeline |
|---|---|---|
| Target state | Noisy, position-difference velocity | **4-state constant-velocity Kalman tracker** |
| Association | Simple nearest-neighbor matches | **Innovation-gated greedy nearest-neighbor matching** |
| Velocity | Cartesian finite differences | **Doppler updates + tangential velocity smoothing** |
| Track lifecycle | Sparse track validation | **Four-hit confirmation, confidence decay, stale expiration** |
| Trajectory decision | Closing speed and deterministic CPA | **CPA uncertainty, velocity confidence, radial agreement, multi-frame consistency** |
| Alert decision | Immediate response to risk transitions | **Persistent threat confirmation and release hysteresis** |
| Direction and motors | Basic directional mapping | **Stable bearing classification, minimum alert duration, cooldown, event-rate limiting** |
| Debug visibility | Prediction and alert can be conflated | **Separate predictor output, threat decision, and physical haptic events** |

The optimized system is designed to distinguish a target moving *near* the wearer from one truly on a plausible collision trajectory. Tracking uncertainty and repeated consistency checks reduce spurious commands while preserving response to urgent threats. Persistent hazards should not generate an unlimited stream of repeated haptic pulses. Predictor mistakes remain measurable rather than being concealed by haptic suppression.

Remaining false warnings are concentrated in **close passes, crossing pedestrians, turn-away trajectories, and stop/change-of-direction cases**. The **3.04 events/min** result is still too frequent for real-world use; the project is not finished or safety validated.

### State flow in the optimized design

```text
Ground-truth scenario or RD-03D detections
  -> radar visibility / noise / dropouts / timestamps
  -> multi-target track association and Kalman state
  -> confidence and relative-motion estimation
  -> closing speed + predicted TCPA/DCPA + uncertainty
  -> multi-frame threat confirmation
  -> direction and urgency selection
  -> haptic state machine and event logging
```

The simulation's optimized algorithm **has not been ported to the ESP32 C++ firmware**. On the firmware's experimental feature branch, the physical front haptic controller has initial integration; the other three channels, calibrated IMU compensation, and the optimized Kalman pipeline are not yet deployed.

## ESP32 feasibility and research limitations

The local evaluation estimated ~4–8 kB of tracker working memory for ten tracks, with less needed for the RD-03D three-target interface. Association is bounded for a small target count; 2x2 Kalman innovation inversion can be implemented explicitly with fixed-size arrays and float arithmetic. The optimized algorithm took **0.187 ms per 20 ms step on the development Mac**. This is **not an ESP32 benchmark**. A nominal 50 Hz application schedule does not mean the RD-03D itself supplies 50 reliable measurements per second.

Hardware limitations to validate before deployment:

1. RD-03D Doppler sign, X/Y orientation, timestamp accuracy, quantization, and latency.
2. Detection sensitivity and errors versus distance, bearing, body shielding, clothing, and neck-warmer movement.
3. Identity stability across multiple targets, crossing trajectories, bursty UART delivery, and bad frames.
4. Ghost tracks caused by multipath and clutter.
5. Gyroscope axis, bias, and timestamp alignment; MPU-6050 alone cannot provide drift-free translational motion.
6. Actual ESP32 CPU time, memory and sensor/motor bus contention.
7. Real sensor coverage for rear and side directions, and real DRV2605L pulse behavior.
8. False warnings and missed/late warnings from labeled **real** approach, near-miss, stop, and turn-away experiments.

### Next step: publish and validate local artifacts

The local study reportedly generated `simulink/SpideySense_RadarSpecStudy.slx`, scripts, scenarios, CSV/MAT results, phase-specific reports, tests, and figures. **Those binary and local files are not part of this documentation-only commit.** Once synchronized from the development Mac, this document can link directly to reproducible model/source/result files. Use the locally generated recorded-radar replay script (`spideyReplayRD03D.m`) to evaluate authentic sensor logs.

> Research note: A result with zero observed simulated false alerts would not establish a zero false-alert probability. All rates and requirements here depend on the synthetic scenario distribution and must be independently validated using real measurements.
