# Phase 2 algorithm optimization report

## Executive summary

Phase 2 preserved the Phase 1 datasets and evaluated four algorithms with identical scenarios and random seeds. The study executed 240 tuning trials on a development subset, 768 main evaluation trials, and 360 radar-stress trials: 1,368 experiments in total. The final benchmark contains 24 scenarios, including 13 collision and 11 non-collision cases, with eight Monte Carlo seeds per variant.

Variant D reduced false haptic activation events from 64.68 to 3.04/min on the expanded benchmark, a 95.3% reduction. It delivered at least 1 second of lead time in 102 of 104 collision trials (98.08%), missed no modeled collision, and produced a mean lead time of 2.17 s. The two late cases were severe-dropout head-on trials with 0.66 s and 0.70 s lead. The historical Phase 1 value was 73.3 events/min; its scenario mix differs from the expanded Phase 2 benchmark. On the two shared walk-past/cross-front classes, the Phase 2 seeded comparison fell from 71.16 to 4.38 events/min.

These results satisfy the preliminary study objectives. They are simulation evidence and are not a safety certification.

## Algorithms

### Variant A: original baseline

The unchanged Phase 1 alpha-beta tracker feeds the original CPA, closing-speed, clearance, and horizon tests. Each raw warning rising edge creates an event.

### Variant B: improved tracking

Variant B uses a four-state constant-velocity Kalman filter per track, a chi-square-style innovation gate, global greedy nearest-neighbor assignment, covariance propagation during misses, four-hit confirmation, confidence decay, stale-track expiration, scalar radial-Doppler updates, and tangential velocity smoothing. It keeps the original CPA thresholds.

### Variant C: improved prediction

Variant C adds trajectory confidence, velocity-uncertainty limits, a CPA uncertainty bound, minimum closing speed, radial-velocity agreement, and two-frame consistency. The CPA bound is an engineering acceptance rule and is not called a calibrated collision probability.

### Variant D: optimized pipeline

Variant D adds a threat-decision and haptic state machine. It confirms a new threat, releases obsolete predictions after hysteresis, holds direction through brief bearing jitter, maintains a minimum alert duration, applies a cooldown and maximum repeat frequency, prioritizes the strongest threat, and permits immediate escalation. Unknown or stale sensor state is explicit and never interpreted as clear.

## Method

Twelve parameter combinations were evaluated on ten tuning scenarios with two seeds each. The locked choice used a 1.5-sigma CPA bound, two decision-confirmation frames, and a maximum repeat rate of 0.25 Hz. The holdout subset excluded all ten tuning scenarios. Main evaluation used seeds 2101-2108 plus deterministic scenario offsets. Radar-stress evaluation used three independent seeds at high-performance, balanced, and noisy/dropout configurations.

All variants saw the same measurements for the same scenario/seed/configuration. Ground-truth clearance-boundary time determined warning lead. False-warning rate counts physical haptic activation events in non-collision trials; predictor false transitions are reported separately. Confidence intervals are 95% normal intervals for continuous means and Wilson intervals for timely proportions.

## Main results

| Metric | Original A | Improved Tracking B | Improved Prediction C | Optimized D |
|---|---:|---:|---:|---:|
| False warnings/min | 64.68 | 5.36 | 5.80 | **3.04** |
| Predictor false transitions/min | 64.68 | 5.36 | 5.80 | 5.80 |
| Timely warning rate | 100.00% | 94.23% | 98.08% | **98.08%** |
| Missed warning rate | 0.00% | 0.00% | 0.00% | **0.00%** |
| Late warning rate | 0.00% | 5.77% | 1.92% | 1.92% |
| Mean warning lead time | 2.75 s | 2.05 s | 2.21 s | **2.17 s** |
| Direction accuracy | 94.87% | 95.16% | 95.59% | **95.52%** |
| Tracking RMSE | 0.213 m | 0.140 m | 0.140 m | **0.140 m** |
| Velocity RMSE | 1.409 m/s | 0.422 m/s | 0.422 m/s | **0.422 m/s** |
| Processing time/step | 0.121 ms | 0.141 ms | 0.152 ms | **0.187 ms** |

Variant D's false-warning 95% interval was 2.15-3.93/min. Its timely-warning Wilson interval was 93.26-99.47%, reflecting the limited 104-collision sample. Mean lead time had a 2.07-2.26 s interval. On the untouched holdout, Variant D produced zero false events in 32 non-collision trials, timely warnings in 78 of 80 collision trials, and a 2.17 s mean lead.

Improved tracking accounts for most false-warning reduction and the 70% velocity-RMSE reduction. Prediction validation restored timing lost by conservative track confirmation. The decision state machine then reduced physical events while preserving the predictor metric for diagnosis.

## Radar stress results for Variant D

| Configuration | False events/min | Timely rate | Mean lead | Tracking RMSE | Velocity RMSE |
|---|---:|---:|---:|---:|---:|
| 12 m, 150 deg, 50 Hz, low noise | 6.03 | 95.24% | 2.01 s | 0.159 m | 0.311 m/s |
| 8 m, 120 deg, 20 Hz, moderate noise | 6.98 | 71.43% | 1.85 s | 0.312 m | 0.557 m/s |
| 12 m/50 Hz with 0.25 m, 5 deg, Pd 0.85 and 15% frame loss | 9.05 | 80.95% | 1.84 s | 0.392 m | 0.583 m/s |

The stress sample is 30 trials per variant/configuration and is deliberately smaller than the main benchmark. It supports keeping the Phase 1 high-performance radar target; algorithm changes did not compensate for low update rate or severe dropout.

## Safety and nuisance trade-off

Variant B minimized raw predictor false transitions but reduced timely warnings to 94.23%. Variant C accepted additional conservative trajectory warnings and restored timely performance to 98.08%. Variant D reduced physical retriggers to 3.04/min without changing Variant C's 5.80/min predictor error rate. The selected point therefore meets both preliminary objectives without introducing missed collisions in this sample, at the cost of 0.58 s less mean lead than Variant A.

The remaining two late warnings occurred only in the severe intermittent-detection collision scenario. Increasing confirmation or tightening CPA acceptance further would likely reduce nuisance alerts while worsening these cases. The plotted trade-off and saved per-trial rows should be used when new physical data changes the target envelope.

## Model and reproducibility

`models/SpideySense_RadarSpecStudy.slx` contains Scenario Generator, Configurable Radar Sensor, Target Tracking, Wearer Motion Compensation, Collision Prediction, Threat Decision, Directional Haptic Feedback, and Metrics and Logging subsystems. `spideyPrepareModelDemo` selects variants A-D. `spideyBuildModel` regenerates the model, and `spideyRunPhase2All` reproduces data, tests, and figures.

The automated regression suite passed 13 of 13 tests. It checks collision, pass, receding, stationary-obstacle, stale-state, four-direction, independent motor, no-retrigger, aggregate false-warning, timing, numeric validity, and all four Simulink variants.

## Limitations

The tracker uses greedy nearest-neighbor association and can swap identities at crossings. The motion model is constant velocity. The false-alarm model does not reproduce multipath or correlated ghosts. Radar and IMU noise models require physical calibration. Mac MATLAB execution time is useful for relative comparison only and is not an ESP32 benchmark. The 1 second/95% targets remain preliminary design assumptions.
