function results = run_spideysense_tests(outputDir)
%RUN_SPIDEYSENSE_TESTS Base MATLAB fallback because Simulink Test is absent.
if nargin<1
    root=fileparts(fileparts(mfilename('fullpath'))); outputDir=fullfile(root,'results');
end
root=fileparts(fileparts(mfilename('fullpath')));
spideySetupEnvironment();
tests={ ...
    "approaching target warns",@testApproach; ...
    "passing target does not warn",@testPassing; ...
    "receding target does not warn",@testReceding; ...
    "wearer approaching obstacle warns",@testObstacle; ...
    "missing frames remain unknown",@testUnknown; ...
    "front left right rear selection",@testDirections; ...
    "four motors independently controlled",@testMotors; ...
    "low update rate delays confirmation",@testUpdateRate; ...
    "noise and misses appear in metrics",@testNoiseAndMisses; ...
    "outputs remain numerically valid",@testNumerics; ...
    "saved Simulink model executes",@testModel};
n=size(tests,1); name=strings(n,1); passed=false(n,1); message=strings(n,1); durationS=zeros(n,1);
for i=1:n
    name(i)=tests{i,1}; tic;
    try
        tests{i,2}(); passed(i)=true; message(i)="PASS";
    catch ME
        message(i)=string(ME.identifier)+": "+string(ME.message);
    end
    durationS(i)=toc;
end
results=table(name,passed,message,durationS);
if ~isfolder(outputDir), mkdir(outputDir); end
writetable(results,fullfile(outputDir,'automated_test_results.csv'));
save(fullfile(outputDir,'automated_test_results.mat'),'results');
disp(results);
assert(all(passed),'SpideySense:TestFailure','%d of %d automated tests failed.',sum(~passed),n);
end

function [cfg,s]=deterministic(index)
cfg=spideyDefaultConfig(); sc=spideyScenarioCatalog(); s=sc(index);
cfg.radar.maxRangeM=25; cfg.radar.horizontalFovDeg=180; cfg.radar.rangeStdM=0;
cfg.radar.angleStdDeg=0; cfg.radar.radialVelocityStdMps=0;
cfg.radar.probabilityDetection=1; cfg.radar.frameDropProbability=0;
cfg.radar.falseAlarmRateHz=0; cfg.radar.latencyS=0; cfg.imu.gyroNoiseStdRadS=0;
cfg.imu.gyroBiasStdRadS=0; cfg.imu.useIdealYawReference=true;
end

function testApproach()
[cfg,s]=deterministic(1); r=spideyRunScenario(s,cfg,1);
assert(any(r.warning.risk>0)); assert(r.metrics.warningLeadTimeS>0);
end

function testPassing()
[cfg,s]=deterministic(4); r=spideyRunScenario(s,cfg,2); assert(~any(r.warning.risk>0));
end

function testReceding()
[cfg,s]=deterministic(1); s.id="receding"; s.expectedCollision=false;
s.targets.position0M=[0 2]; s.targets.velocity0Mps=[0 1]; s.durationS=4;
r=spideyRunScenario(s,cfg,3); assert(~any(r.warning.risk>0));
end

function testObstacle()
[cfg,s]=deterministic(6); r=spideyRunScenario(s,cfg,4); assert(any(r.warning.risk>0));
end

function testUnknown()
[cfg,s]=deterministic(1); cfg.radar.frameDropProbability=1;
r=spideyRunScenario(s,cfg,5); assert(~any(r.sensor.environmentKnown)); assert(~any(r.warning.risk));
end

function testDirections()
expected=[1 4 2 3]; idx=[1 8 9 10];
for k=1:4
    [cfg,s]=deterministic(idx(k)); r=spideyRunScenario(s,cfg,10+k);
    w=find(r.warning.risk>0,1); assert(~isempty(w)); assert(r.warning.direction(w)==expected(k));
end
end

function testMotors()
expected=[1 4 2 3]; idx=[1 8 9 10];
activated=false(1,4);
for k=1:4
    [cfg,s]=deterministic(idx(k)); r=spideyRunScenario(s,cfg,20+k);
    M=[r.haptic.front r.haptic.right r.haptic.rear r.haptic.left];
    assert(max(M(:,expected(k)))>0); activated=activated|max(M,[],1)>0;
end
assert(all(activated));
end

function testUpdateRate()
[cfg,s]=deterministic(1); slow=cfg; slow.radar.updateRateHz=5; fast=cfg; fast.radar.updateRateHz=50;
rSlow=spideyRunScenario(s,slow,31); rFast=spideyRunScenario(s,fast,31);
tSlow=rSlow.time(find(any(rSlow.tracks.valid,2),1)); tFast=rFast.time(find(any(rFast.tracks.valid,2),1));
assert(tSlow>tFast);
end

function testNoiseAndMisses()
[cfg,s]=deterministic(1); s.overrides=struct(); clean=spideyRunScenario(s,cfg,41);
cfg.radar.rangeStdM=0.4; cfg.radar.angleStdDeg=10; cfg.radar.probabilityDetection=0.7; cfg.radar.frameDropProbability=0.2;
noisy=spideyRunScenario(s,cfg,41);
assert(noisy.metrics.rangeRmseM>clean.metrics.rangeRmseM);
assert(sum(noisy.sensor.frameReceived)<sum(clean.sensor.frameReceived));
end

function testNumerics()
[cfg,s]=deterministic(11); r=spideyRunScenario(s,cfg,51);
assert(all(isfinite(r.warning.risk))); assert(all(isfinite(r.haptic.front)));
v=r.tracks.positionM(isfinite(r.tracks.positionM)); assert(all(isfinite(v)));
end

function testModel()
root=fileparts(fileparts(mfilename('fullpath'))); model=fullfile(root,'models','SpideySense_RadarSpecStudy.slx');
spideyPrepareModelDemo('walk_toward'); load_system(model); out=sim('SpideySense_RadarSpecStudy');
y=out.spideyModelOutput.signals.values; assert(~isempty(y)); assert(all(isfinite(y(:)))); assert(max(y(:,8))>=1);
end
