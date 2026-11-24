function cfg = spideyDefaultConfig()
%SPIDEYDEFAULTCONFIG Baseline engineering assumptions for the radar study.
% Values are simulation inputs, not measured RD-03D specifications.

cfg.simulation.dt = 0.02;                 % ESP32 algorithm period, s (50 Hz)
cfg.simulation.seed = 7303;

cfg.radar.minRangeM = 0.15;
cfg.radar.maxRangeM = 8.0;
cfg.radar.horizontalFovDeg = 120;
cfg.radar.rangeStdM = 0.10;
cfg.radar.angleStdDeg = 3.0;
cfg.radar.radialVelocityStdMps = 0.15;
cfg.radar.updateRateHz = 20;
cfg.radar.probabilityDetection = 0.95;
cfg.radar.frameDropProbability = 0.02;
cfg.radar.falseAlarmRateHz = 0.05;
cfg.radar.maxTargets = 5;
cfg.radar.latencyS = 0.08;
cfg.radar.useRadialVelocity = true;
cfg.radar.radialVelocityBlend = 0.25;

cfg.tracker.alpha = 0.72;
cfg.tracker.beta = 0.18;
cfg.tracker.associationGateM = 1.2;
cfg.tracker.maxSpeedMps = 12;
cfg.tracker.confirmHits = 2;
cfg.tracker.maxMisses = 8;
cfg.tracker.staleTimeS = 0.60;
cfg.tracker.maxTracks = 10;

cfg.imu.gyroNoiseStdRadS = deg2rad(0.35);
cfg.imu.gyroBiasStdRadS = deg2rad(0.6);
cfg.imu.accelNoiseStdMps2 = 0.08;
cfg.imu.useIdealYawReference = false;

% These defaults mirror mmWave_Radar/CollisionPredictor.h.
cfg.collision.predictionHorizonS = 3.0;
cfg.collision.warningClearanceM = 0.80;
cfg.collision.bodyClearanceM = 0.55;
cfg.collision.criticalClearanceM = 0.35;
cfg.collision.highRiskTtcS = 1.50;
cfg.collision.criticalTtcS = 0.75;
cfg.collision.minimumClosingSpeedMps = 0.10;

cfg.haptic.latencyS = 0.06;
cfg.haptic.holdS = 0.25;
cfg.haptic.cooldownS = 0.15;
cfg.haptic.moderate = [0.35 0.09 90];     % period, on-time, intensity
cfg.haptic.high = [0.34 0.16 165];
cfg.haptic.critical = [0.32 0.25 235];

cfg.requirements.reactionTimeS = 1.0;
cfg.requirements.clearanceM = cfg.collision.warningClearanceM;
cfg.requirements.leadTimeSuccessFraction = 0.95;
end
