# Spidey Sense MATLAB/Simulink radar study

This directory contains the reproducible Phase 1 radar specification study and Phase 2 collision-warning optimization. It was executed with MATLAB R2026b Update 1 and Simulink 26.2 through the MATLAB MCP Server and Simulink Agentic Toolkit. No specialized radar, tracking, or Simulink Test products were installed, so the implementation uses base MATLAB and Simulink.

## Phase 2 result

The optimized Variant D reduced false haptic activation events from 64.68 to 3.04/min on the expanded benchmark while producing timely warnings in 102 of 104 collision trials (98.08%), no missed collisions, and 2.17 s mean lead. The historical Phase 1 high-performance result was 73.3 events/min on a smaller scenario mix. These are preliminary simulation results rather than a safety certification.

## Run Phase 2

From MATLAB:

```matlab
cd('/Users/kevinghobrial/Desktop/mmWave-Radar')
addpath('simulink/scripts','simulink/scenarios','simulink/tests')
summary = spideyRunPhase2All(false);  % true regenerates the .slx first
```

The command runs 240 tuning trials, 768 main evaluation trials, 360 radar-stress trials, 13 regression tests, and figure generation with fixed random seeds. Existing Phase 1 files remain untouched.

Individual Phase 2 commands:

```matlab
spideySetupEnvironment();
study = spideyRunPhase2Study('simulink/results/phase2');
tests = run_spideysense_phase2_tests('simulink/results/phase2');
figures = spideyGeneratePhase2Figures( ...
    'simulink/results/phase2/phase2_study.mat', ...
    'simulink/results/phase2/figures');
```

Select a saved-model demonstration variant:

```matlab
spideyPrepareModelDemo('walk_toward','D');
out = sim('simulink/models/SpideySense_RadarSpecStudy.slx');
```

Variants are A original, B improved tracking, C improved prediction, and D full optimized pipeline.

## Run preserved Phase 1

```matlab
summary = spideyRunAll(false);  % true regenerates the .slx first
```

Phase 1 contains 1,543 baseline/sweep/candidate trials plus 80 target-capacity trials. Its results remain in `results/`; Phase 2 writes only to `results/phase2/`.

## Directory layout

- `models/`: saved executable Simulink model.
- `scenarios/`: 15 Phase 1 scenarios and 9 Phase 2 challenges.
- `scripts/`: configuration, sensor/tracker/predictor algorithms, model stages, orchestration, replay, and plots.
- `tests/`: MATLAB assertion suites for Phase 1 and Phase 2.
- `data/`: processed RD-03D CSV replay schema example.
- `results/`: preserved Phase 1 MAT/CSV/figures.
- `results/phase2/`: Phase 2 trials, traces, summaries, tests, and figures.
- `docs/`: Phase 1 requirements and Phase 2 analysis/implementation reports.

## Model architecture

`models/SpideySense_RadarSpecStudy.slx` contains eight connected subsystems:

1. Scenario Generator
2. Configurable Radar Sensor
3. Target Tracking
4. Wearer Motion Compensation
5. Collision Prediction
6. Threat Decision
7. Directional Haptic Feedback
8. Metrics and Logging

The saved model is a deterministic stage-interface demonstration. `spideyRunScenarioVariant.m` is the multi-target stochastic experimental implementation and records every measurement, association, covariance, CPA estimate, decision transition, and haptic event. `spideyBuildModel.m` regenerates the `.slx` file.

## Phase 2 result files

- `phase2_study.mat`: configurations, representative traces, all tables, and locked tuning choice.
- `phase2_tuning_results.csv`: 12 development-set parameter combinations.
- `phase2_trials.csv`: 1,128 evaluation and radar-stress trial rows.
- `phase2_variant_summary.csv`: all-set and untouched-holdout comparison.
- `phase2_scenario_summary.csv`: per-scenario metrics.
- `phase2_radar_config_summary.csv`: high-performance, balanced, and dropout/noise stress results.
- `phase2_false_warning_events.csv`: traceable inferred cause for each false event.
- `phase2_test_results.csv` and `.mat`: executed 13-test evidence.
- `figures/*.png`: 11 exported comparison and diagnostic figures.

Reports:

- `docs/false_alarm_analysis.md`
- `docs/algorithm_optimization_report.md`
- `docs/esp32_implementation_plan.md`
- `docs/radar_requirements.md` (preserved Phase 1 report)

## Recorded radar replay

`spideyReplayRD03D` accepts processed target CSV data with `timestamp_s` or `timestamp_ms`, `x_m` or `x_mm`, `y_m` or `y_mm`, optional `target_id`, and optional `radial_velocity_mps` or `radial_velocity_cms`.

```matlab
replay = spideyReplayRD03D('simulink/data/rd03d_replay_schema.csv', ...
    'simulink/results/replayed_targets.csv');
```

Simulated truth, simulated noisy detections, and recorded UART targets remain separately labeled. UART target packets are processed detections rather than raw RF/IQ samples.

## Conventions

- `+X`: right
- `+Y`: forward
- bearing: `atan2(X,Y)`
- direction codes: 1 front, 2 right, 3 rear, 4 left
- risk codes: 0 none, 1 moderate, 2 high, 3 critical

The one-second warning and 95% timely-rate objectives are preliminary design assumptions.
