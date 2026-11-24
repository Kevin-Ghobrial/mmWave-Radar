function result = spideyRunScenario(scenario, cfg, seed)
%SPIDEYRUNSCENARIO Execute one end-to-end stochastic radar simulation.
% The sensor receives ground truth, but the tracker and predictor receive only
% noisy range/bearing/radial-Doppler detections after configured latency.

if nargin < 3, seed = cfg.simulation.seed; end
rng(seed, 'twister');
cfg = applyOverrides(cfg, scenario.overrides);
dt = cfg.simulation.dt;
t = (0:dt:scenario.durationS)';
n = numel(t);
nTargets = numel(scenario.targets);

[wearerPos, wearerVel, yaw, yawRate] = wearerTruth(scenario.wearer, t);
[targetPos, targetVel] = targetTruth(scenario.targets, t);
[localPos, localVel] = relativeTruth(targetPos, targetVel, wearerPos, wearerVel, yaw, yawRate);

maxTracks = cfg.tracker.maxTracks;
trackPos = nan(n,maxTracks,2); trackVel = nan(n,maxTracks,2);
trackIds = nan(n,maxTracks); trackConfidence = zeros(n,maxTracks);
trackTruthLabel = zeros(n,maxTracks); trackValid = false(n,maxTracks);
rawRisk = zeros(n,1); rawDirection = zeros(n,1); rawTrackId = zeros(n,1);
selectedTruthId = zeros(n,1); environmentKnown = false(n,1);
detectionCount = zeros(n,1); frameReceived = false(n,1);

tracks = emptyTracks(maxTracks);
nextTrackId = 1; nextRadarTime = 0;
queueRelease = zeros(0,1); queueFrames = cell(0,1);
lastFrameTime = -inf; firstDetectionTime = NaN;
rangeErrors = []; velocityErrors = []; positionErrors = [];
gyroBias = cfg.imu.gyroBiasStdRadS * randn;

for k = 1:n
    now = t(k);
    if now + dt/4 >= nextRadarTime
        while nextRadarTime <= now + dt/4
            frameTime = nextRadarTime;
            idx = max(1,min(n,round(frameTime/dt)+1));
            if rand >= cfg.radar.frameDropProbability
                detections = sensorFrame(squeeze(localPos(idx,:,:)), ...
                    squeeze(localVel(idx,:,:)), scenario.targets, cfg, scenario.coverage);
                queueRelease(end+1,1) = frameTime + cfg.radar.latencyS; %#ok<AGROW>
                queueFrames{end+1,1} = detections; %#ok<AGROW>
            end
            nextRadarTime = nextRadarTime + 1/cfg.radar.updateRateHz;
        end
    end

    due = find(queueRelease <= now + dt/4);
    if ~isempty(due)
        for q = due(:)'
            detections = queueFrames{q};
            frameReceived(k) = true;
            lastFrameTime = now;
            detectionCount(k) = detectionCount(k) + numel(detections);
            if isnan(firstDetectionTime) && any([detections.truthId] > 0)
                firstDetectionTime = now;
            end
            for d = 1:numel(detections)
                if detections(d).truthId > 0
                    rangeErrors(end+1,1) = hypot(detections(d).x,detections(d).y) - detections(d).trueRange; %#ok<AGROW>
                end
            end
            [tracks,nextTrackId] = trackerUpdate(tracks,detections,now,nextTrackId,cfg);
        end
        keep = true(size(queueRelease)); keep(due) = false;
        queueRelease = queueRelease(keep); queueFrames = queueFrames(keep);
    end

    environmentKnown(k) = (now-lastFrameTime) <= cfg.tracker.staleTimeS;
    yawEstimate = yawRate(k);
    if ~cfg.imu.useIdealYawReference
        yawEstimate = yawEstimate + gyroBias + cfg.imu.gyroNoiseStdRadS*randn;
    end

    best = struct('risk',0,'direction',0,'tcpa',inf,'trackId',0,'truthId',0);
    for j = 1:maxTracks
        if ~tracks(j).active, continue; end
        age = now-tracks(j).lastUpdate;
        if age > cfg.tracker.staleTimeS, continue; end
        p = tracks(j).pos + tracks(j).vel*age;
        v = tracks(j).vel;
        est = collisionEstimate(p,v,yawEstimate,cfg.collision);
        trackPos(k,j,:) = p; trackVel(k,j,:) = v;
        trackIds(k,j) = tracks(j).id; trackConfidence(k,j) = tracks(j).confidence;
        trackTruthLabel(k,j) = tracks(j).truthLabel;
        trackValid(k,j) = tracks(j).confirmed;
        if tracks(j).confirmed && (est.risk > best.risk || ...
                (est.risk == best.risk && est.risk > 0 && est.tcpa < best.tcpa))
            best = struct('risk',est.risk,'direction',est.direction,'tcpa',est.tcpa, ...
                'trackId',tracks(j).id,'truthId',tracks(j).truthLabel);
        end

        truthIdx = find([scenario.targets.id] == tracks(j).truthLabel,1);
        if ~isempty(truthIdx) && tracks(j).confirmed
            pTruth = squeeze(localPos(k,truthIdx,:))';
            vTruth = squeeze(localVel(k,truthIdx,:))';
            positionErrors(end+1,1) = norm(p-pTruth); %#ok<AGROW>
            velocityErrors(end+1,1) = norm(v-vTruth); %#ok<AGROW>
        end
    end
    if environmentKnown(k)
        rawRisk(k) = best.risk; rawDirection(k) = best.direction;
        rawTrackId(k) = best.trackId; selectedTruthId(k) = best.truthId;
    end
end

[motor,commandRisk,commandDirection] = hapticTimeline(t,rawRisk,rawDirection,cfg.haptic);
metrics = calculateMetrics(t,scenario,cfg,localPos,rawRisk,rawDirection,selectedTruthId, ...
    firstDetectionTime,positionErrors,velocityErrors,rangeErrors,frameReceived);

result = struct();
result.scenario = scenario; result.config = cfg; result.seed = seed; result.time = t;
result.truth = struct('wearerPositionM',wearerPos,'wearerVelocityMps',wearerVel, ...
    'yawRad',yaw,'yawRateRadS',yawRate,'targetPositionM',targetPos, ...
    'targetVelocityMps',targetVel,'localPositionM',localPos,'localVelocityMps',localVel);
result.sensor = struct('detectionCount',detectionCount,'frameReceived',frameReceived, ...
    'environmentKnown',environmentKnown);
result.tracks = struct('positionM',trackPos,'velocityMps',trackVel,'id',trackIds, ...
    'confidence',trackConfidence,'truthLabelForMetrics',trackTruthLabel,'valid',trackValid);
result.warning = struct('risk',rawRisk,'direction',rawDirection,'trackId',rawTrackId, ...
    'truthIdForMetrics',selectedTruthId,'commandRisk',commandRisk, ...
    'commandDirection',commandDirection);
result.haptic = struct('front',motor(:,1),'right',motor(:,2), ...
    'rear',motor(:,3),'left',motor(:,4));
result.metrics = metrics;
end

function cfg = applyOverrides(cfg, overrides)
if isempty(fieldnames(overrides)), return; end
names = fieldnames(overrides);
for i=1:numel(names), cfg.radar.(names{i}) = overrides.(names{i}); end
end

function [p,v,yaw,yawRate] = wearerTruth(w,t)
n=numel(t); p=zeros(n,2); v=zeros(n,2); yaw=zeros(n,1); yawRate=zeros(n,1);
p(1,:)=w.position0M; v(1,:)=w.velocity0Mps; yaw(1)=w.yaw0Rad;
for k=2:n
    v(k,:)=v(k-1,:); yawRate(k)=yawRate(k-1);
    seg=find(w.velocitySegments(:,1)<=t(k),1,'last');
    if ~isempty(seg), v(k,:)=w.velocitySegments(seg,2:3); end
    yseg=find(w.yawSegments(:,1)<=t(k),1,'last');
    if ~isempty(yseg), yawRate(k)=w.yawSegments(yseg,2); end
    p(k,:)=p(k-1,:)+v(k-1,:)*(t(k)-t(k-1));
    yaw(k)=yaw(k-1)+yawRate(k-1)*(t(k)-t(k-1));
end
end

function [p,v] = targetTruth(targets,t)
n=numel(t); m=numel(targets); p=zeros(n,m,2); v=zeros(n,m,2);
for j=1:m
    p(1,j,:)=targets(j).position0M; v(1,j,:)=targets(j).velocity0Mps;
    for k=2:n
        vv=squeeze(v(k-1,j,:))';
        seg=find(targets(j).velocitySegments(:,1)<=t(k),1,'last');
        if ~isempty(seg), vv=targets(j).velocitySegments(seg,2:3); end
        v(k,j,:)=vv; p(k,j,:)=squeeze(p(k-1,j,:))'+squeeze(v(k-1,j,:))'*(t(k)-t(k-1));
    end
end
end

function [lp,lv] = relativeTruth(tp,tv,wp,wv,yaw,yawRate)
[n,m,~]=size(tp); lp=zeros(n,m,2); lv=zeros(n,m,2);
for k=1:n
    right=[cos(yaw(k)) -sin(yaw(k))]; forward=[sin(yaw(k)) cos(yaw(k))];
    R=[right;forward];
    for j=1:m
        pr=R*(squeeze(tp(k,j,:))-wp(k,:)');
        vr=R*(squeeze(tv(k,j,:))-wv(k,:)');
        lp(k,j,:)=pr;
        lv(k,j,:)=[vr(1)-yawRate(k)*pr(2); vr(2)+yawRate(k)*pr(1)];
    end
end
end

function det = sensorFrame(localPos,localVel,targets,cfg,coverage)
det=struct('x',{},'y',{},'radial',{},'truthId',{},'trueRange',{});
if isempty(localPos), return; end
if isvector(localPos), localPos=reshape(localPos,1,2); localVel=reshape(localVel,1,2); end
for j=1:size(localPos,1)
    p=localPos(j,:); r=hypot(p(1),p(2)); b=atan2(p(1),p(2));
    inFov = coverage=="full360" || abs(rad2deg(b)) <= cfg.radar.horizontalFovDeg/2;
    if r<cfg.radar.minRangeM || r>cfg.radar.maxRangeM || ~inFov || rand>cfg.radar.probabilityDetection
        continue
    end
    rm=max(cfg.radar.minRangeM,r+cfg.radar.rangeStdM*randn);
    bm=b+deg2rad(cfg.radar.angleStdDeg)*randn;
    radial=dot(localVel(j,:),p/max(r,eps))+cfg.radar.radialVelocityStdMps*randn;
    det(end+1)=struct('x',rm*sin(bm),'y',rm*cos(bm),'radial',radial, ...
        'truthId',targets(j).id,'trueRange',r); %#ok<AGROW>
end
if rand < cfg.radar.falseAlarmRateHz/cfg.radar.updateRateHz
    r=cfg.radar.minRangeM+(cfg.radar.maxRangeM-cfg.radar.minRangeM)*rand;
    if coverage=="full360", b=-pi+2*pi*rand; else, b=deg2rad(cfg.radar.horizontalFovDeg)*(rand-0.5); end
    det(end+1)=struct('x',r*sin(b),'y',r*cos(b),'radial',2*randn, ...
        'truthId',0,'trueRange',NaN); %#ok<AGROW>
end
if numel(det)>cfg.radar.maxTargets
    [~,order]=sort(arrayfun(@(d) hypot(d.x,d.y),det)); det=det(order(1:cfg.radar.maxTargets));
end
end

function tr = emptyTracks(n)
one=struct('active',false,'confirmed',false,'id',0,'pos',[0 0],'vel',[0 0], ...
    'lastUpdate',-inf,'hits',0,'misses',0,'confidence',0,'truthLabel',0);
tr=repmat(one,n,1);
end

function [tr,nextId] = trackerUpdate(tr,det,now,nextId,cfg)
active=find([tr.active]); assignedTrack=false(size(tr)); assignedDet=false(size(det));
pairs=zeros(0,3);
for ii=1:numel(active)
    j=active(ii); dt=max(0,now-tr(j).lastUpdate); pred=tr(j).pos+tr(j).vel*dt;
    gate=cfg.tracker.associationGateM+min(2,cfg.tracker.maxSpeedMps*dt*0.15);
    for d=1:numel(det)
        dist=norm([det(d).x det(d).y]-pred);
        if dist<=gate, pairs(end+1,:)=[dist j d]; end %#ok<AGROW>
    end
end
if ~isempty(pairs)
    pairs=sortrows(pairs,1);
    for q=1:size(pairs,1)
        j=pairs(q,2); d=pairs(q,3);
        if assignedTrack(j)||assignedDet(d), continue; end
        dt=max(now-tr(j).lastUpdate,1/cfg.radar.updateRateHz);
        pred=tr(j).pos+tr(j).vel*dt; z=[det(d).x det(d).y]; residual=z-pred;
        tr(j).pos=pred+cfg.tracker.alpha*residual;
        tr(j).vel=tr(j).vel+(cfg.tracker.beta/dt)*residual;
        if cfg.radar.useRadialVelocity
            los=tr(j).pos/max(norm(tr(j).pos),eps);
            tr(j).vel=tr(j).vel+cfg.radar.radialVelocityBlend* ...
                (det(d).radial-dot(tr(j).vel,los))*los;
        end
        speed=norm(tr(j).vel); if speed>cfg.tracker.maxSpeedMps, tr(j).vel=tr(j).vel/speed*cfg.tracker.maxSpeedMps; end
        tr(j).lastUpdate=now; tr(j).hits=tr(j).hits+1; tr(j).misses=0;
        tr(j).confidence=min(1,tr(j).confidence+0.25); tr(j).confirmed=tr(j).hits>=cfg.tracker.confirmHits;
        tr(j).truthLabel=det(d).truthId; assignedTrack(j)=true; assignedDet(d)=true;
    end
end
for j=active(:)'
    if ~assignedTrack(j)
        dt=max(0,now-tr(j).lastUpdate); tr(j).pos=tr(j).pos+tr(j).vel*dt; tr(j).lastUpdate=now;
        tr(j).misses=tr(j).misses+1; tr(j).confidence=max(0,tr(j).confidence-0.12);
        if tr(j).misses>cfg.tracker.maxMisses, tr(j).active=false; tr(j).confirmed=false; end
    end
end
for d=1:numel(det)
    if assignedDet(d), continue; end
    j=find(~[tr.active],1); if isempty(j), continue; end
    tr(j).active=true; tr(j).id=nextId; nextId=nextId+1;
    tr(j).pos=[det(d).x det(d).y]; tr(j).vel=det(d).radial*tr(j).pos/max(norm(tr(j).pos),eps);
    tr(j).lastUpdate=now; tr(j).hits=1; tr(j).misses=0; tr(j).confidence=0.25;
    tr(j).truthLabel=det(d).truthId; tr(j).confirmed=cfg.tracker.confirmHits<=1;
end
end

function e = collisionEstimate(p,v,yawRate,c)
% Matches firmware geometry and clockwise-positive yaw correction.
v=[v(1)+yawRate*p(2), v(2)-yawRate*p(1)]; r=norm(p); speed2=dot(v,v);
e=struct('risk',0,'direction',directionFromPosition(p),'tcpa',inf,'cpa',r,'closing',0);
if r<0.05 || speed2<0.0025, return; end
rv=dot(p,v); e.closing=-rv/r; e.tcpa=-rv/speed2;
if e.tcpa<=0 || e.tcpa>c.predictionHorizonS, return; end
e.cpa=norm(p+v*e.tcpa);
if e.closing<c.minimumClosingSpeedMps, return; end
if e.cpa<=c.criticalClearanceM && e.tcpa<=c.criticalTtcS, e.risk=3;
elseif e.cpa<=c.bodyClearanceM && e.tcpa<=c.highRiskTtcS, e.risk=2;
elseif e.cpa<=c.warningClearanceM, e.risk=1; end
end

function d=directionFromPosition(p)
a=rad2deg(atan2(p(1),p(2))); aa=abs(a);
if aa<45, d=1; elseif aa>=135, d=3; elseif a>=0, d=2; else, d=4; end
end

function [motor,delayedRisk,delayedDir]=hapticTimeline(t,risk,dir,h)
n=numel(t); dt=t(2)-t(1); delay=max(0,round(h.latencyS/dt));
delayedRisk=zeros(n,1); delayedDir=zeros(n,1);
if delay<n, delayedRisk(delay+1:end)=risk(1:end-delay); delayedDir(delay+1:end)=dir(1:end-delay); end
motor=zeros(n,4); lastThreat=-inf(1,4); heldRisk=zeros(1,4);
for k=1:n
    d=delayedDir(k); r=delayedRisk(k);
    if r>0 && d>=1 && d<=4, lastThreat(d)=t(k); heldRisk(d)=r; end
    for j=1:4
        if t(k)-lastThreat(j)<=h.holdS
            rr=heldRisk(j); if rr==1, pat=h.moderate; elseif rr==2, pat=h.high; else, pat=h.critical; end
            if mod(t(k)-lastThreat(j),pat(1))<=pat(2), motor(k,j)=pat(3)/255; end
        elseif t(k)-lastThreat(j)>h.holdS+h.cooldownS
            heldRisk(j)=0;
        end
    end
end
end

function m=calculateMetrics(t,scenario,cfg,lp,risk,dir,truthId,firstDetection,posErr,velErr,rangeErr,frames)
dist=squeeze(sqrt(sum(lp.^2,3))); if isvector(dist), dist=dist(:); end
cross=find(any(dist<=cfg.requirements.clearanceM,2),1);
if isempty(cross), collisionTime=NaN; else, collisionTime=t(cross); end
w=find(risk>0,1); if isempty(w), firstWarning=NaN; else, firstWarning=t(w); end
if isnan(collisionTime)||isnan(firstWarning), lead=NaN; else, lead=collisionTime-firstWarning; end
expected=scenario.expectedCollision;
missed=expected && isnan(firstWarning); late=expected && (~isnan(firstWarning)) && lead<cfg.requirements.reactionTimeS;
rise=find(diff([0;risk>0])==1); falseRate=0;
if ~expected, falseRate=numel(rise)/(max(t(end),eps)/60); end
directionCorrect=NaN;
if ~isempty(w) && truthId(w)>0
    idx=find([scenario.targets.id]==truthId(w),1);
    if ~isempty(idx), truthDirection=directionFromPosition(squeeze(lp(w,idx,:))'); directionCorrect=double(dir(w)==truthDirection); end
end
m=struct('firstDetectionTimeS',firstDetection,'firstWarningTimeS',firstWarning, ...
    'groundTruthBoundaryTimeS',collisionTime,'warningLeadTimeS',lead, ...
    'missedWarning',double(missed),'lateWarning',double(late), ...
    'falseAlarmsPerMinute',falseRate,'directionCorrect',directionCorrect, ...
    'trackingRmseM',rmsOrNaN(posErr),'velocityRmseMps',rmsOrNaN(velErr), ...
    'rangeRmseM',rmsOrNaN(rangeErr),'frameReceiptFraction',mean(frames), ...
    'processingAndAlertLatencyS',cfg.radar.latencyS+cfg.haptic.latencyS);
end

function x=rmsOrNaN(v)
if isempty(v), x=NaN; else, x=sqrt(mean(v.^2,'omitnan')); end
end
