function cfg = spideyPhase2Config(variant)
%SPIDEYPHASE2CONFIG High-performance radar and Phase 2 algorithm settings.
if nargin<1, variant="D"; end
cfg=spideyDefaultConfig();
cfg.radar.maxRangeM=12;
cfg.radar.horizontalFovDeg=150;
cfg.radar.updateRateHz=50;
cfg.radar.rangeStdM=0.05;
cfg.radar.angleStdDeg=1;
cfg.radar.probabilityDetection=0.99;
cfg.radar.maxTargets=10;
cfg.radar.latencyS=0.04;

cfg.phase2.variant=upper(string(variant));
cfg.phase2.tracker.accelNoiseMps2=1.2;
cfg.phase2.tracker.positionNoiseFloorM=0.06;
cfg.phase2.tracker.gateChi2=16.0;          % widened gate after Phase 2 tuning
cfg.phase2.tracker.confirmHits=4;
cfg.phase2.tracker.maxMisses=12;
cfg.phase2.tracker.staleTimeS=0.45;
cfg.phase2.tracker.initialVelocityStdMps=3.0;
cfg.phase2.tracker.radialVelocityUpdate=true;
cfg.phase2.tracker.tangentialSmoothingAlpha=0.25;
cfg.phase2.tracker.confidenceRise=0.18;
cfg.phase2.tracker.confidenceFall=0.10;

cfg.phase2.predictor.minimumClosingSpeedMps=0.25;
cfg.phase2.predictor.warningClearanceM=0.80;
cfg.phase2.predictor.maxVelocityStdMps=3.0;
cfg.phase2.predictor.maxCpaStdM=1.50;
cfg.phase2.predictor.cpaCertaintySigma=1.50; % radial-trajectory lower CPA bound; not probability
cfg.phase2.predictor.minimumConfidence=0.40;
cfg.phase2.predictor.radialAgreementMps=0.75;
cfg.phase2.predictor.consistencyFrames=2;
cfg.phase2.predictor.releaseFrames=2;

cfg.phase2.decision.confirmFrames=2;
cfg.phase2.decision.releaseFrames=2;
cfg.phase2.decision.directionHoldFrames=5;
cfg.phase2.decision.escalationImmediate=true;

cfg.phase2.haptic.minimumAlertS=0.25;
cfg.phase2.haptic.cooldownS=1.0;
cfg.phase2.haptic.maxRepeatRateHz=0.25;
cfg.phase2.haptic.cancelObsoleteFrames=2;
cfg.phase2.haptic.directionChangeDeg=65;
end
