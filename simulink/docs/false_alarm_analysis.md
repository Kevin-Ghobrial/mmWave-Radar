# Phase 2 false-warning analysis

## Scope and evidence

This analysis uses the preserved Phase 1 outputs in `results/` and the Phase 2 outputs in `results/phase2/`. Phase 2 added nine challenge cases to the original 15 scenarios, used fixed random seeds, and logged measurement, track, predictor, threat-decision, and haptic-event states. Root-cause labels are diagnostic inferences from simulation ground truth and traces; they are not proven causal classifications from physical radar data.

Phase 1 counted every transition from no raw predictor warning to a warning as a new false-warning event. The high-performance candidate produced 73.3 events/min in its non-collision cases. This metric correctly exposed predictor chatter, but it mixed trajectory errors with repeated haptic activations for one continuing situation.

## Baseline mechanism

The original pipeline used a gated alpha-beta tracker. Its velocity correction contains `beta/dt`, so measurement residuals are amplified at the 50 Hz sensor rate. The raw constant-velocity closest-point-of-approach (CPA) test then warned whenever closing speed, CPA, and horizon thresholds were met. It had no covariance test, multi-frame trajectory validation, persistent threat state, or event rate limit.

On the expanded 24-scenario benchmark, Variant A generated 64.68 false haptic events/min. Its 662 logged main-set false events were classified as:

| Inferred cause | Events | Evidence |
|---|---:|---|
| C. Velocity estimate | 59 | Large velocity error drove the predicted CPA inside the corridor. |
| D. Trajectory prediction | 370 | The estimated trajectory passed the geometric test while ground-truth CPA remained outside the clearance boundary or the target later turned away. |
| E. Repeated haptic warning | 233 | A continuing situation toggled off and on and was counted as another activation. |

The simulated clutter-only case produced no warning. Variant A recorded one ghost-associated warning over all 192 main trials, while Variant D recorded none. False target detections were therefore a minor contributor under the defined clutter model. The baseline recorded 12 truth-label switches and 548 track initializations; the Kalman variants recorded 10 switches and 473 initializations. Association helped, but velocity quality and temporal decision logic were the larger effects.

## Non-collision scenario breakdown

Each entry is the mean haptic activation event rate across eight identical-seed trials at 12 m, 150 degrees, and 50 Hz.

| Scenario | Variant A events/min | Variant D events/min | Primary inferred mechanism |
|---|---:|---:|---|
| Walk past outside corridor | 113.57 | 0.00 | Noisy lateral velocity and repeated raw CPA entries. |
| Cross in front | 28.75 | 8.75 | Short intervals with estimated CPA inside 0.8 m. |
| Wearer rotation, stationary target | 0.00 | 0.00 | Rotation compensation was adequate in these seeds. |
| Two targets crossing | 0.00 | 0.00 | Association switches occurred, but did not create a haptic event. |
| Target stops or changes direction | 135.00 | 8.57 | Constant-velocity prediction lags a maneuver. |
| Close pass at 0.95 m | 230.36 | 7.50 | Noise moves an intentionally difficult near-boundary pass inside the warning corridor. |
| Brief approach then turn away | 146.79 | 8.57 | A valid short-term approach becomes obsolete after the turn. |
| FOV edge pass | 6.67 | 0.00 | Track entry/exit transients. |
| Clutter only | 0.00 | 0.00 | Confirmation rejected isolated false detections. |
| Lateral wearer pass | 0.00 | 0.00 | Relative-motion handling did not create a false warning. |
| Rotate and translate near target | 50.36 | 0.00 | Baseline relative-velocity instability; improved tracking and validation removed events. |

Variant D's remaining 30 main-set false events were all labeled trajectory-prediction errors: 14 in crossing-front, 7 in close-pass, 8 in turn-away, and 1 in target-maneuver traces. The optimized haptic state machine did not repeatedly activate for a persistent threat.

## Category conclusions

### A. False detections

The elevated-clutter scenario produced zero haptic warnings after confirmation. This result only covers the simulator's independent false-alarm model. Multipath and coherent ghost tracks require physical data.

### B. Incorrect tracking

Innovation-gated constant-velocity Kalman tracking reduced position RMSE from 0.213 m to 0.140 m and velocity RMSE from 1.409 m/s to 0.422 m/s. Truth-label switches fell from 12 to 10. The crossing-target challenge did not generate false haptic events, though ten switches across the main Kalman runs show that nearest-neighbor association is still imperfect.

### C. Inaccurate relative velocity

Velocity instability was a direct baseline cause in 59 main-set events. Covariance propagation, radial-Doppler updates, tangential smoothing, and four-hit confirmation removed that classified cause from Variant D's main evaluation.

### D. Incorrect collision prediction

This remains the limiting cause. A constant-velocity model cannot instantly represent a target turn or stop, and a 0.95 m true pass lies close to the 0.8 m corridor relative to measurement and tracking uncertainty. Variant D treats its CPA uncertainty test as a conservative bound, not a calibrated collision probability.

### E. Repeated haptic warning

Variant D separates predictor state, persistent threat state, and physical activation event. Confirmation, release hysteresis, minimum duration, cooldown, and escalation handling reduced repeated activations from 233 main-set events to zero. Predictor false transitions remained 5.80/min while haptic events were 3.04/min, so the report does not hide prediction errors behind the controller.

### F. Wearer motion compensation

The rotate-and-translate challenge improved from 50.36 to zero events/min. This simulation has known wearer truth and a noisy gyro model; it does not establish that an MPU-6050 can estimate translation. A six-axis IMU cannot supply bounded absolute translation by double integration. Physical integration needs an external velocity/position cue, radar ego-motion estimate, step model, or another ranging source.

## Remaining work

The remaining false events cluster around near-boundary passes and maneuvers. Physical trials should measure target-size effects, multipath ghosts, radar-provided radial-velocity sign, timestamp jitter, and actual head/torso motion. Those data are needed before converting the conservative CPA bound into a validated statistical risk model.
