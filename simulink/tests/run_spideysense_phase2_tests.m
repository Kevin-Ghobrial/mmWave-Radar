function results = run_spideysense_phase2_tests(outputDir)
%RUN_SPIDEYSENSE_PHASE2_TESTS Regression tests for optimized pipeline.
if nargin<1, outputDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results','phase2'); end
spideySetupEnvironment(); tests={ ...
    "Phase 1 results preserved",@testPhase1Preserved; ...
    "Kalman tracking improves velocity",@testTrackingImprovement; ...
    "optimized pass-by suppression",@testPassBy; ...
    "fast collision timely warning",@testFastCollision; ...
    "stationary obstacle still warns",@testObstacle; ...
    "receding target remains quiet",@testReceding; ...
    "stale data remains unknown",@testUnknown; ...
    "four directions remain correct",@testDirections; ...
    "persistent threat is not retriggered",@testPersistentThreat; ...
    "aggregate false warnings below objective",@testFalseObjective; ...
    "collision timing objective retained",@testTimingObjective; ...
    "variant outputs numerically valid",@testNumerics; ...
    "all Simulink variants execute",@testSimulinkVariants};
n=size(tests,1); name=strings(n,1); passed=false(n,1); message=strings(n,1); durationS=zeros(n,1);
for i=1:n
    name(i)=tests{i,1}; tic;
    try
        tests{i,2}(); passed(i)=true; message(i)="PASS";
    catch ME, message(i)=string(ME.identifier)+": "+string(ME.message); end
    durationS(i)=toc;
end
results=table(name,passed,message,durationS); if ~isfolder(outputDir), mkdir(outputDir); end
writetable(results,fullfile(outputDir,'phase2_test_results.csv')); save(fullfile(outputDir,'phase2_test_results.mat'),'results');
disp(results); assert(all(passed),'SpideySense:Phase2TestFailure','%d of %d Phase 2 tests failed.',sum(~passed),n);
end

function testPhase1Preserved()
root=fileparts(fileparts(mfilename('fullpath'))); T=readtable(fullfile(root,'results','experiment_trials.csv'));
assert(height(T)==1543); assert(isfile(fullfile(root,'docs','radar_requirements.md')));
end

function testTrackingImprovement()
sc=spideyPhase2Scenarios(); a=spideyRunScenarioVariant(sc(4),spideyPhase2Config('A'),401);
b=spideyRunScenarioVariant(sc(4),spideyPhase2Config('B'),401);
assert(b.metrics.velocityRmseMps<a.metrics.velocityRmseMps);
end

function testPassBy()
sc=spideyPhase2Scenarios(); cfg=deterministic('D'); r=spideyRunScenarioVariant(sc(4),cfg,402);
assert(~any(r.haptic.event));
end

function testFastCollision()
sc=spideyPhase2Scenarios(); r=spideyRunScenarioVariant(sc(15),spideyPhase2Config('D'),122);
assert(~r.metrics.missedWarning&&r.metrics.warningLeadTimeS>=1);
end

function testObstacle()
sc=spideyPhase2Scenarios(); r=spideyRunScenarioVariant(sc(6),deterministic('D'),403);
assert(any(r.haptic.event)&&r.metrics.warningLeadTimeS>=1);
end

function testReceding()
sc=spideyPhase2Scenarios(); s=sc(1); s.expectedCollision=false; s.targets.position0M=[0 2];
s.targets.velocity0Mps=[0 1]; s.durationS=4; r=spideyRunScenarioVariant(s,deterministic('D'),404);
assert(~any(r.haptic.event));
end

function testUnknown()
sc=spideyPhase2Scenarios(); cfg=deterministic('D'); cfg.radar.frameDropProbability=1;
r=spideyRunScenarioVariant(sc(1),cfg,405); assert(~any(r.sensor.environmentKnown)&&~any(r.haptic.event));
end

function testDirections()
sc=spideyPhase2Scenarios(); idx=[1 8 9 10]; expected=[1 4 2 3];
for k=1:4
    r=spideyRunScenarioVariant(sc(idx(k)),deterministic('D'),410+k); q=find(r.haptic.event,1);
    assert(~isempty(q)&&r.haptic.eventDirection(q)==expected(k));
end
end

function testPersistentThreat()
sc=spideyPhase2Scenarios(); r=spideyRunScenarioVariant(sc(1),spideyPhase2Config('D'),420);
assert(sum(r.haptic.event)<=2);
end

function testFalseObjective()
sc=spideyPhase2Scenarios(); ids=find(~[sc.expectedCollision]); events=0; minutes=0;
for s=ids, r=spideyRunScenarioVariant(sc(s),spideyPhase2Config('D'),430+s); events=events+sum(r.haptic.event); minutes=minutes+r.time(end)/60; end
assert(events/minutes<5);
end

function testTimingObjective()
root=fileparts(fileparts(mfilename('fullpath')));
S=load(fullfile(root,'results','phase2','phase2_study.mat'),'variantSummary');
q=S.variantSummary(S.variantSummary.split=="all"&S.variantSummary.variant=="D",:);
assert(height(q)==1&&q.timelyWarningRate>=0.95&&q.missedWarningRate==0);
end

function testNumerics()
sc=spideyPhase2Scenarios(); r=spideyRunScenarioVariant(sc(11),spideyPhase2Config('D'),480);
assert(all(isfinite(r.predictor.risk))); x=r.tracks.positionM(isfinite(r.tracks.positionM)); assert(all(isfinite(x)));
end

function testSimulinkVariants()
root=fileparts(fileparts(mfilename('fullpath'))); model=fullfile(root,'models','SpideySense_RadarSpecStudy.slx'); load_system(model);
for v=["A","B","C","D"]
    clear spideyModelSensor spideyModelTracker spideyModelCollision spideyModelThreatDecision
    spideyPrepareModelDemo('walk_toward',v); out=sim('SpideySense_RadarSpecStudy'); y=out.spideyModelOutput.signals.values;
    assert(~isempty(y)&&all(isfinite(y(:)))&&max(y(:,8))>=1);
end
end

function cfg=deterministic(v)
cfg=spideyPhase2Config(v); cfg.radar.rangeStdM=0; cfg.radar.angleStdDeg=0;
cfg.radar.radialVelocityStdMps=0; cfg.radar.probabilityDetection=1; cfg.radar.frameDropProbability=0;
cfg.radar.falseAlarmRateHz=0; cfg.radar.latencyS=0; cfg.imu.gyroNoiseStdRadS=0;
cfg.imu.gyroBiasStdRadS=0; cfg.imu.useIdealYawReference=true;
end
