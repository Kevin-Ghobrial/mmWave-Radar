function result = spideyRunScenarioVariant(scenario,cfg,seed)
%SPIDEYRUNSCENARIOVARIANT Instrumented Phase 2 pipeline for variants A-D.
% A: Phase 1 alpha-beta tracker and CPA predictor.
% B: constant-velocity Kalman tracker, original CPA thresholds.
% C: Kalman tracker plus uncertainty, Doppler agreement, and consistency.
% D: C plus persistent threat decision and event-based haptic controller.

if nargin<3, seed=cfg.simulation.seed; end
started=tic; rng(seed,'twister'); cfg=applyOverrides(cfg,scenario.overrides);
variant=upper(string(cfg.phase2.variant)); dt=cfg.simulation.dt;
t=(0:dt:scenario.durationS)'; n=numel(t);
[wearerPos,wearerVel,yaw,yawRate]=wearerTruth(scenario.wearer,t);
[targetPos,targetVel]=targetTruth(scenario.targets,t);
[localPos,localVel]=relativeTruth(targetPos,targetVel,wearerPos,wearerVel,yaw,yawRate);

M=cfg.tracker.maxTracks; tracks=emptyTracks(M); nextTrackId=1; nextRadarTime=0;
queueRelease=zeros(0,1); queueFrames=cell(0,1); lastFrameTime=-inf;
trackPos=nan(n,M,2); trackVel=nan(n,M,2); trackVelStd=nan(n,M);
trackCpaStd=nan(n,M); trackIds=zeros(n,M); trackTruth=zeros(n,M);
trackConfidence=zeros(n,M); trackValid=false(n,M);
measurementPos=nan(n,cfg.radar.maxTargets,2); measurementTruth=zeros(n,cfg.radar.maxTargets);
frameReceived=false(n,1); falseDetectionCount=zeros(n,1); detectionCount=zeros(n,1);
environmentKnown=false(n,1); firstDetectionTime=NaN;
candidateRisk=zeros(n,1); predictorRisk=zeros(n,1); predictorDirection=zeros(n,1);
predictorTrack=zeros(n,1); predictorTruth=zeros(n,1); predTcpa=nan(n,1);
predCpa=nan(n,1); predCpaStd=nan(n,1); predClosing=nan(n,1);
decisionRisk=zeros(n,1); decisionDirection=zeros(n,1); decisionTrack=zeros(n,1);
hapticEvent=false(n,1); hapticEventRisk=zeros(n,1); hapticEventDirection=zeros(n,1);
motor=zeros(n,4); gyroBias=cfg.imu.gyroBiasStdRadS*randn;
identitySwitches=0; trackInitializations=0; associationRejects=0;
positionErrors=[]; velocityErrors=[]; rangeErrors=[];
decisionState=initialDecisionState();

for k=1:n
    now=t(k);
    if now+dt/4>=nextRadarTime
        while nextRadarTime<=now+dt/4
            frameTime=nextRadarTime; idx=max(1,min(n,round(frameTime/dt)+1));
            if rand>=cfg.radar.frameDropProbability
                det=sensorFrame(squeeze(localPos(idx,:,:)),squeeze(localVel(idx,:,:)),scenario.targets,cfg,scenario.coverage);
                queueRelease(end+1,1)=frameTime+cfg.radar.latencyS; queueFrames{end+1,1}=det; %#ok<AGROW>
            end
            nextRadarTime=nextRadarTime+1/cfg.radar.updateRateHz;
        end
    end

    due=find(queueRelease<=now+dt/4);
    if ~isempty(due)
        for q=due(:)'
            det=queueFrames{q}; frameReceived(k)=true; lastFrameTime=now;
            detectionCount(k)=detectionCount(k)+numel(det);
            falseDetectionCount(k)=falseDetectionCount(k)+sum([det.truthId]==0);
            if isnan(firstDetectionTime)&&any([det.truthId]>0), firstDetectionTime=now; end
            for d=1:min(numel(det),cfg.radar.maxTargets)
                measurementPos(k,d,:)=[det(d).x det(d).y]; measurementTruth(k,d)=det(d).truthId;
                if det(d).truthId>0, rangeErrors(end+1,1)=hypot(det(d).x,det(d).y)-det(d).trueRange; end %#ok<AGROW>
            end
            if variant=="A"
                [tracks,nextTrackId,stats]=baselineTrackerUpdate(tracks,det,now,nextTrackId,cfg);
            else
                [tracks,nextTrackId,stats]=kalmanTrackerUpdate(tracks,det,now,nextTrackId,cfg);
            end
            identitySwitches=identitySwitches+stats.identitySwitches;
            trackInitializations=trackInitializations+stats.initializations;
            associationRejects=associationRejects+stats.rejected;
        end
        keep=true(size(queueRelease)); keep(due)=false; queueRelease=queueRelease(keep); queueFrames=queueFrames(keep);
    end

    environmentKnown(k)=(now-lastFrameTime)<=trackerStale(cfg,variant);
    yawEstimate=yawRate(k);
    if ~cfg.imu.useIdealYawReference
        yawEstimate=yawEstimate+gyroBias+cfg.imu.gyroNoiseStdRadS*randn;
    end
    best=emptyEstimate();
    for j=1:M
        if ~tracks(j).active, continue; end
        age=now-tracks(j).lastUpdate; if age>trackerStale(cfg,variant), continue; end
        [xNow,PNow]=predictTrack(tracks(j),age,cfg,variant); p=xNow(1:2)'; v=xNow(3:4)';
        if variant=="A"||variant=="B"
            est=baselineEstimate(p,v,yawEstimate,cfg.collision);
            tracks(j).threatHits=double(est.risk>0); tracks(j).threatMisses=double(est.risk==0);
        else
            est=robustEstimate(p,v,PNow,yawEstimate,tracks(j),cfg);
            if est.preliminaryRisk>0
                tracks(j).threatHits=tracks(j).threatHits+1; tracks(j).threatMisses=0;
            else
                tracks(j).threatMisses=tracks(j).threatMisses+1;
                if tracks(j).threatMisses>=cfg.phase2.predictor.releaseFrames, tracks(j).threatHits=0; end
            end
            if tracks(j).threatHits>=cfg.phase2.predictor.consistencyFrames, est.risk=est.preliminaryRisk; else, est.risk=0; end
        end
        trackPos(k,j,:)=p; trackVel(k,j,:)=v; trackIds(k,j)=tracks(j).id;
        trackTruth(k,j)=tracks(j).truthLabel; trackConfidence(k,j)=tracks(j).confidence;
        trackValid(k,j)=tracks(j).confirmed; trackVelStd(k,j)=sqrt(max(PNow(3,3),PNow(4,4)));
        trackCpaStd(k,j)=est.cpaStd;
        truthIdx=find([scenario.targets.id]==tracks(j).truthLabel,1);
        if ~isempty(truthIdx)&&tracks(j).confirmed
            pt=squeeze(localPos(k,truthIdx,:))'; vt=squeeze(localVel(k,truthIdx,:))';
            positionErrors(end+1,1)=norm(p-pt); velocityErrors(end+1,1)=norm(v-vt); %#ok<AGROW>
        end
        if tracks(j).confirmed&&isBetter(est,best)
            best=est; best.trackId=tracks(j).id; best.truthId=tracks(j).truthLabel;
        end
    end

    if environmentKnown(k)
        candidateRisk(k)=best.preliminaryRisk; predictorRisk(k)=best.risk;
        predictorDirection(k)=best.direction; predictorTrack(k)=best.trackId; predictorTruth(k)=best.truthId;
        predTcpa(k)=best.tcpa; predCpa(k)=best.cpa; predCpaStd(k)=best.cpaStd; predClosing(k)=best.closing;
    end

    if variant=="D"
        [decisionState,decision,hEvent]=updateDecision(decisionState,best,environmentKnown(k),now,cfg);
        decisionRisk(k)=decision.risk; decisionDirection(k)=decision.direction; decisionTrack(k)=decision.trackId;
        if hEvent.fire
            hapticEvent(k)=true; hapticEventRisk(k)=hEvent.risk; hapticEventDirection(k)=hEvent.direction;
        end
        motor(k,:)=eventMotor(now,decisionState,cfg);
    else
        decisionRisk(k)=predictorRisk(k); decisionDirection(k)=predictorDirection(k); decisionTrack(k)=predictorTrack(k);
    end
end

if variant~="D"
    hapticEvent=[false;diff(decisionRisk>0)==1]; hapticEventRisk(hapticEvent)=decisionRisk(hapticEvent);
    hapticEventDirection(hapticEvent)=decisionDirection(hapticEvent);
    motor=legacyHaptic(t,decisionRisk,decisionDirection,cfg.haptic);
end

events=classifyEvents(t,hapticEvent,hapticEventRisk,hapticEventDirection,decisionTrack,predictorTruth, ...
    predCpa,trackVel,trackIds,trackTruth,localPos,localVel,scenario,cfg);
metrics=calculateMetrics(t,scenario,cfg,localPos,firstDetectionTime,predictorRisk,decisionRisk, ...
    hapticEvent,hapticEventDirection,predictorTruth,positionErrors,velocityErrors,rangeErrors, ...
    frameReceived,identitySwitches,trackInitializations,events,toc(started));

result=struct('scenario',scenario,'config',cfg,'seed',seed,'variant',variant,'time',t);
result.truth=struct('wearerPositionM',wearerPos,'wearerVelocityMps',wearerVel,'yawRad',yaw, ...
    'yawRateRadS',yawRate,'targetPositionM',targetPos,'targetVelocityMps',targetVel, ...
    'localPositionM',localPos,'localVelocityMps',localVel);
result.sensor=struct('measurementPositionM',measurementPos,'measurementTruthForMetrics',measurementTruth, ...
    'detectionCount',detectionCount,'falseDetectionCount',falseDetectionCount, ...
    'frameReceived',frameReceived,'environmentKnown',environmentKnown);
result.tracks=struct('positionM',trackPos,'velocityMps',trackVel,'velocityStdMps',trackVelStd, ...
    'cpaStdM',trackCpaStd,'id',trackIds,'truthLabelForMetrics',trackTruth, ...
    'confidence',trackConfidence,'valid',trackValid,'identitySwitches',identitySwitches, ...
    'initializations',trackInitializations,'associationRejects',associationRejects);
result.predictor=struct('candidateRisk',candidateRisk,'risk',predictorRisk,'direction',predictorDirection, ...
    'trackId',predictorTrack,'truthIdForMetrics',predictorTruth,'tcpaS',predTcpa, ...
    'cpaM',predCpa,'cpaStdM',predCpaStd,'closingSpeedMps',predClosing);
result.decision=struct('risk',decisionRisk,'direction',decisionDirection,'trackId',decisionTrack);
result.haptic=struct('event',hapticEvent,'eventRisk',hapticEventRisk,'eventDirection',hapticEventDirection, ...
    'front',motor(:,1),'right',motor(:,2),'rear',motor(:,3),'left',motor(:,4));
result.events=events; result.metrics=metrics;
end

function cfg=applyOverrides(cfg,o)
if isempty(fieldnames(o)), return; end
f=fieldnames(o); for i=1:numel(f), cfg.radar.(f{i})=o.(f{i}); end
end

function s=trackerStale(cfg,variant)
if variant=="A", s=cfg.tracker.staleTimeS; else, s=cfg.phase2.tracker.staleTimeS; end
end

function tr=emptyTracks(n)
one=struct('active',false,'confirmed',false,'id',0,'x',zeros(4,1),'P',eye(4), ...
    'lastUpdate',-inf,'hits',0,'consecutiveHits',0,'misses',0,'confidence',0, ...
    'truthLabel',0,'lastRadial',NaN,'threatHits',0,'threatMisses',0);
tr=repmat(one,n,1);
end

function [tr,nextId,stats]=baselineTrackerUpdate(tr,det,now,nextId,cfg)
stats=struct('identitySwitches',0,'initializations',0,'rejected',0);
active=find([tr.active]); usedT=false(size(tr)); usedD=false(size(det)); pairs=zeros(0,3);
for j=active(:)'
    dt=max(0,now-tr(j).lastUpdate); pred=tr(j).x(1:2)'+tr(j).x(3:4)'*dt;
    gate=cfg.tracker.associationGateM+min(2,cfg.tracker.maxSpeedMps*dt*0.15);
    for d=1:numel(det)
        dist=norm([det(d).x det(d).y]-pred); if dist<=gate, pairs(end+1,:)=[dist j d]; end %#ok<AGROW>
    end
end
if ~isempty(pairs)
    pairs=sortrows(pairs,1);
    for q=1:size(pairs,1)
        j=pairs(q,2); d=pairs(q,3); if usedT(j)||usedD(d), continue; end
        dt=max(now-tr(j).lastUpdate,1/cfg.radar.updateRateHz); pred=tr(j).x(1:2)'+tr(j).x(3:4)'*dt;
        z=[det(d).x det(d).y]; res=z-pred; tr(j).x(1:2)= (pred+cfg.tracker.alpha*res)';
        tr(j).x(3:4)=tr(j).x(3:4)+(cfg.tracker.beta/dt)*res';
        if cfg.radar.useRadialVelocity
            los=tr(j).x(1:2)/max(norm(tr(j).x(1:2)),eps);
            tr(j).x(3:4)=tr(j).x(3:4)+cfg.radar.radialVelocityBlend*(det(d).radial-tr(j).x(3:4)'*los)*los;
        end
        if tr(j).truthLabel>0&&det(d).truthId>0&&tr(j).truthLabel~=det(d).truthId, stats.identitySwitches=stats.identitySwitches+1; end
        tr(j).truthLabel=det(d).truthId; tr(j).lastRadial=det(d).radial; tr(j).lastUpdate=now;
        tr(j).hits=tr(j).hits+1; tr(j).consecutiveHits=tr(j).consecutiveHits+1; tr(j).misses=0;
        tr(j).confidence=min(1,tr(j).confidence+0.25); tr(j).confirmed=tr(j).hits>=cfg.tracker.confirmHits;
        tr(j).P=diag([cfg.radar.rangeStdM^2 cfg.radar.rangeStdM^2 1 1]); usedT(j)=true; usedD(d)=true;
    end
end
for j=active(:)'
    if ~usedT(j)
        dt=max(0,now-tr(j).lastUpdate); tr(j).x(1:2)=tr(j).x(1:2)+tr(j).x(3:4)*dt; tr(j).lastUpdate=now;
        tr(j).misses=tr(j).misses+1; tr(j).consecutiveHits=0; tr(j).confidence=max(0,tr(j).confidence-0.12);
        if tr(j).misses>cfg.tracker.maxMisses, tr(j).active=false; tr(j).confirmed=false; end
    end
end
for d=1:numel(det)
    if usedD(d), continue; end
    j=find(~[tr.active],1); if isempty(j), stats.rejected=stats.rejected+1; continue; end
    p=[det(d).x;det(d).y]; los=p/max(norm(p),eps); tr(j)=emptyTracks(1); tr(j).active=true;
    tr(j).id=nextId; nextId=nextId+1; tr(j).x=[p;det(d).radial*los]; tr(j).lastUpdate=now;
    tr(j).hits=1; tr(j).consecutiveHits=1; tr(j).confidence=0.25; tr(j).truthLabel=det(d).truthId;
    tr(j).lastRadial=det(d).radial; tr(j).P=diag([0.25 0.25 9 9]); stats.initializations=stats.initializations+1;
end
end

function [tr,nextId,stats]=kalmanTrackerUpdate(tr,det,now,nextId,cfg)
stats=struct('identitySwitches',0,'initializations',0,'rejected',0); active=find([tr.active]);
usedT=false(size(tr)); usedD=false(size(det)); pairs=zeros(0,4); H=[1 0 0 0;0 1 0 0];
for j=active(:)'
    dt=max(now-tr(j).lastUpdate,1/cfg.radar.updateRateHz); [xp,Pp]=cvPredict(tr(j).x,tr(j).P,dt,cfg);
    for d=1:numel(det)
        z=[det(d).x;det(d).y]; R=measurementCov(z,cfg); S=H*Pp*H'+R; innov=z-H*xp;
        d2=innov'*(S\innov); if d2<=cfg.phase2.tracker.gateChi2, pairs(end+1,:)=[d2 j d dt]; end %#ok<AGROW>
    end
end
if ~isempty(pairs)
    pairs=sortrows(pairs,1);
    for q=1:size(pairs,1)
        j=pairs(q,2); d=pairs(q,3); dt=pairs(q,4); if usedT(j)||usedD(d), continue; end
        previousVelocity=tr(j).x(3:4);
        [xp,Pp]=cvPredict(tr(j).x,tr(j).P,dt,cfg); z=[det(d).x;det(d).y]; R=measurementCov(z,cfg);
        S=H*Pp*H'+R; K=Pp*H'/S; tr(j).x=xp+K*(z-H*xp); tr(j).P=(eye(4)-K*H)*Pp;
        if cfg.phase2.tracker.radialVelocityUpdate
            los=tr(j).x(1:2)/max(norm(tr(j).x(1:2)),eps); Hr=[0 0 los']; Sr=Hr*tr(j).P*Hr'+cfg.radar.radialVelocityStdMps^2;
            Kr=tr(j).P*Hr'/Sr; tr(j).x=tr(j).x+Kr*(det(d).radial-Hr*tr(j).x); tr(j).P=(eye(4)-Kr*Hr)*tr(j).P;
            tangent=[-los(2);los(1)]; newTangential=dot(tr(j).x(3:4),tangent);
            oldTangential=dot(previousVelocity,tangent); a=cfg.phase2.tracker.tangentialSmoothingAlpha;
            radialComponent=dot(tr(j).x(3:4),los);
            tr(j).x(3:4)=radialComponent*los+(a*newTangential+(1-a)*oldTangential)*tangent;
        end
        if tr(j).truthLabel>0&&det(d).truthId>0&&tr(j).truthLabel~=det(d).truthId, stats.identitySwitches=stats.identitySwitches+1; end
        tr(j).truthLabel=det(d).truthId; tr(j).lastRadial=det(d).radial; tr(j).lastUpdate=now;
        tr(j).hits=tr(j).hits+1; tr(j).consecutiveHits=tr(j).consecutiveHits+1; tr(j).misses=0;
        tr(j).confidence=min(1,tr(j).confidence+cfg.phase2.tracker.confidenceRise);
        tr(j).confirmed=tr(j).consecutiveHits>=cfg.phase2.tracker.confirmHits||tr(j).confirmed;
        usedT(j)=true; usedD(d)=true;
    end
end
for j=active(:)'
    if ~usedT(j)
        dt=max(now-tr(j).lastUpdate,1/cfg.radar.updateRateHz); [tr(j).x,tr(j).P]=cvPredict(tr(j).x,tr(j).P,dt,cfg);
        tr(j).lastUpdate=now; tr(j).misses=tr(j).misses+1; tr(j).consecutiveHits=0;
        tr(j).confidence=max(0,tr(j).confidence-cfg.phase2.tracker.confidenceFall);
        if tr(j).misses>cfg.phase2.tracker.maxMisses, tr(j).active=false; tr(j).confirmed=false; end
    end
end
for d=1:numel(det)
    if usedD(d), continue; end
    j=find(~[tr.active],1); if isempty(j), stats.rejected=stats.rejected+1; continue; end
    p=[det(d).x;det(d).y]; los=p/max(norm(p),eps); v=det(d).radial*los; tr(j)=emptyTracks(1);
    tr(j).active=true; tr(j).id=nextId; nextId=nextId+1; tr(j).x=[p;v];
    posVar=max(cfg.phase2.tracker.positionNoiseFloorM,cfg.radar.rangeStdM)^2;
    tr(j).P=diag([posVar posVar cfg.phase2.tracker.initialVelocityStdMps^2 cfg.phase2.tracker.initialVelocityStdMps^2]);
    tr(j).lastUpdate=now; tr(j).hits=1; tr(j).consecutiveHits=1; tr(j).confidence=0.20;
    tr(j).truthLabel=det(d).truthId; tr(j).lastRadial=det(d).radial; stats.initializations=stats.initializations+1;
end
end

function [xp,Pp]=cvPredict(x,P,dt,cfg)
F=[1 0 dt 0;0 1 0 dt;0 0 1 0;0 0 0 1]; q=cfg.phase2.tracker.accelNoiseMps2^2;
G=[dt^2/2 0;0 dt^2/2;dt 0;0 dt]; Q=q*(G*G'); xp=F*x; Pp=F*P*F'+Q;
end

function R=measurementCov(z,cfg)
r=max(norm(z),cfg.radar.minRangeM); sr=max(cfg.phase2.tracker.positionNoiseFloorM,cfg.radar.rangeStdM);
sa=r*deg2rad(cfg.radar.angleStdDeg); R=eye(2)*(sr^2+sa^2/2);
end

function [x,P]=predictTrack(tr,age,cfg,variant)
if age<=0, x=tr.x; P=tr.P; elseif variant=="A", x=tr.x; x(1:2)=x(1:2)+x(3:4)*age; P=tr.P;
else, [x,P]=cvPredict(tr.x,tr.P,age,cfg); end
end

function e=emptyEstimate()
e=struct('risk',0,'preliminaryRisk',0,'direction',0,'tcpa',inf,'cpa',inf,'cpaStd',inf, ...
    'closing',0,'trackId',0,'truthId',0,'score',-inf);
end

function e=baselineEstimate(p,v,yawRate,c)
e=emptyEstimate(); v=[v(1)+yawRate*p(2),v(2)-yawRate*p(1)]; r=norm(p); s2=dot(v,v);
e.direction=directionFromPosition(p); e.cpa=r; e.cpaStd=0;
if r<0.05||s2<0.0025, return; end
e.closing=-dot(p,v)/r; e.tcpa=-dot(p,v)/s2;
if e.tcpa<=0||e.tcpa>c.predictionHorizonS, return; end
e.cpa=norm(p+v*e.tcpa); risk=riskFromGeometry(e.cpa,e.tcpa,e.closing,c,c.warningClearanceM,c.minimumClosingSpeedMps);
e.risk=risk; e.preliminaryRisk=risk; e.score=100*risk-e.tcpa;
end

function e=robustEstimate(p,v,P,yawRate,tr,cfg)
e=emptyEstimate(); v=[v(1)+yawRate*p(2),v(2)-yawRate*p(1)]; r=norm(p); s2=dot(v,v);
e.direction=directionFromPosition(p); e.cpa=r;
if r<0.05||s2<0.0025||~tr.confirmed||tr.confidence<cfg.phase2.predictor.minimumConfidence, return; end
e.closing=-dot(p,v)/r; e.tcpa=-dot(p,v)/s2;
if e.tcpa<=0||e.tcpa>cfg.collision.predictionHorizonS, return; end
closest=p+v*e.tcpa; e.cpa=norm(closest); J=[eye(2) e.tcpa*eye(2)]; Pc=J*P*J';
if e.cpa>0.05, u=closest'/e.cpa; e.cpaStd=sqrt(max(0,u'*Pc*u)); else, e.cpaStd=sqrt(max(0,trace(Pc)/2)); end
velocityStd=sqrt(max(P(3,3),P(4,4))); predictedRadial=-e.closing;
radialOk=isnan(tr.lastRadial)||abs(tr.lastRadial-predictedRadial)<=cfg.phase2.predictor.radialAgreementMps;
uncertaintyOk=velocityStd<=cfg.phase2.predictor.maxVelocityStdMps&&e.cpaStd<=cfg.phase2.predictor.maxCpaStdM;
% Lower confidence bound preserves early warnings when angular uncertainty can
% still place the trajectory inside the corridor. This is a risk score, not a
% calibrated collision probability; multi-frame validation limits toggling.
radiality=e.closing/max(sqrt(s2),eps);
sigmaFactor=0.25;
if radiality>0.70, sigmaFactor=cfg.phase2.predictor.cpaCertaintySigma; end
if e.closing>4, sigmaFactor=max(sigmaFactor,2.0); end
effectiveCpa=max(0,e.cpa-sigmaFactor*e.cpaStd);
if radialOk&&uncertaintyOk
    e.preliminaryRisk=riskFromGeometry(effectiveCpa,e.tcpa,e.closing,cfg.collision, ...
        cfg.phase2.predictor.warningClearanceM,cfg.phase2.predictor.minimumClosingSpeedMps);
end
e.score=100*e.preliminaryRisk+10*tr.confidence-e.tcpa-2*e.cpaStd;
end

function r=riskFromGeometry(cpa,tcpa,closing,c,warningClearance,minClosing)
r=0; if closing<minClosing, return; end
if cpa<=c.criticalClearanceM&&tcpa<=c.criticalTtcS, r=3;
elseif cpa<=c.bodyClearanceM&&tcpa<=c.highRiskTtcS, r=2;
elseif cpa<=warningClearance, r=1; end
end

function yes=isBetter(e,b)
yes=e.risk>b.risk||(e.risk==b.risk&&e.risk>0&&e.score>b.score);
if e.risk==0&&b.risk==0, yes=e.preliminaryRisk>b.preliminaryRisk||(e.preliminaryRisk==b.preliminaryRisk&&e.score>b.score); end
end

function s=initialDecisionState()
s=struct('active',false,'risk',0,'direction',0,'trackId',0,'prospectTrack',0,'confirmCount',0, ...
    'releaseCount',0,'directionCandidate',0,'directionCount',0,'lastEventTime',-inf, ...
    'lastEventTrack',0,'lastEventDirection',0,'lastEventRisk',0, ...
    'eventUntil',-inf,'eventRisk',0,'eventDirection',0);
end

function [s,d,event]=updateDecision(s,best,known,now,cfg)
event=struct('fire',false,'risk',0,'direction',0); valid=known&&best.risk>0;
if ~s.active
    if valid
        if s.prospectTrack==best.trackId, s.confirmCount=s.confirmCount+1; else, s.prospectTrack=best.trackId; s.confirmCount=1; end
        if s.confirmCount>=cfg.phase2.decision.confirmFrames
            s.active=true; s.risk=best.risk; s.direction=best.direction; s.trackId=best.trackId; s.releaseCount=0;
            changedDirection=s.lastEventDirection>0&&best.direction~=s.lastEventDirection&&best.risk>s.lastEventRisk;
            [s,event]=fireEvent(s,now,best.risk,best.direction,best.trackId,cfg,changedDirection);
        end
    else, s.prospectTrack=0; s.confirmCount=0; end
else
    same=valid&&best.trackId==s.trackId;
    if same
        s.releaseCount=0;
        if best.direction==s.direction, s.directionCandidate=0; s.directionCount=0;
        else
            if s.directionCandidate==best.direction, s.directionCount=s.directionCount+1;
            else, s.directionCandidate=best.direction; s.directionCount=1; end
            if s.directionCount>=cfg.phase2.decision.directionHoldFrames
                s.direction=best.direction; s.directionCandidate=0; s.directionCount=0;
            end
        end
        if best.risk>s.risk
            s.risk=best.risk; s.eventRisk=s.risk; s.eventDirection=s.direction;
            s.eventUntil=max(s.eventUntil,now+cfg.phase2.haptic.minimumAlertS);
        else, s.risk=best.risk; end
    elseif valid&&best.risk>s.risk
        s.trackId=best.trackId; s.risk=best.risk; s.direction=best.direction;
        if s.lastEventDirection>0&&s.direction~=s.lastEventDirection&&s.risk>s.lastEventRisk
            [s,event]=fireEvent(s,now,s.risk,s.direction,s.trackId,cfg,true);
        else
            s.eventRisk=s.risk; s.eventDirection=s.direction;
            s.eventUntil=max(s.eventUntil,now+cfg.phase2.haptic.minimumAlertS);
        end
    else
        s.releaseCount=s.releaseCount+1;
        if s.releaseCount>=cfg.phase2.decision.releaseFrames
            s.active=false; s.risk=0; s.direction=0; s.trackId=0; s.confirmCount=0; s.prospectTrack=0;
        end
    end
end
d=struct('risk',s.risk*double(s.active),'direction',s.direction*double(s.active),'trackId',s.trackId*double(s.active));
end

function [s,e]=fireEvent(s,now,risk,direction,trackId,cfg,force)
minInterval=max(cfg.phase2.haptic.cooldownS,1/cfg.phase2.haptic.maxRepeatRateHz);
allowed=force||now-s.lastEventTime>=minInterval; e=struct('fire',allowed,'risk',0,'direction',0);
if allowed
    e.risk=risk; e.direction=direction; s.lastEventTime=now; s.lastEventTrack=trackId;
    s.lastEventDirection=direction; s.lastEventRisk=risk;
    s.eventUntil=now+cfg.phase2.haptic.minimumAlertS;
    s.eventRisk=risk; s.eventDirection=direction;
end
end

function m=eventMotor(now,s,cfg)
m=zeros(1,4); if now>s.eventUntil||s.eventDirection<1, return; end
if s.eventRisk==1, intensity=cfg.haptic.moderate(3); elseif s.eventRisk==2, intensity=cfg.haptic.high(3); else, intensity=cfg.haptic.critical(3); end
m(s.eventDirection)=intensity/255;
end

function m=legacyHaptic(t,risk,dir,h)
n=numel(t); m=zeros(n,4); last=-inf(1,4); held=zeros(1,4);
for k=1:n
    d=dir(k); r=risk(k); if r>0&&d>=1&&d<=4, last(d)=t(k); held(d)=r; end
    for j=1:4
        if t(k)-last(j)<=h.holdS
            if held(j)==1, p=h.moderate; elseif held(j)==2, p=h.high; else, p=h.critical; end
            if mod(t(k)-last(j),p(1))<=p(2), m(k,j)=p(3)/255; end
        end
    end
end
end

function events=classifyEvents(t,eventMask,eventRisk,eventDir,decisionTrack,predictorTruth,predCpa, ...
    trackVel,trackIds,trackTruth,localPos,localVel,scenario,cfg)
idx=find(eventMask); template=struct('timeS',0,'risk',0,'direction',0,'trackId',0,'truthId',0, ...
    'cause',"",'inferred',true,'predictedCpaM',NaN,'trueCpaM',NaN,'velocityErrorMps',NaN,'repeated',false);
events=repmat(template,numel(idx),1); lastTrack=0; lastTime=-inf;
for q=1:numel(idx)
    k=idx(q); trId=decisionTrack(k); if trId==0, trId=0; end
    truthId=predictorTruth(k); velErr=NaN; trueCpa=NaN;
    j=find(trackIds(k,:)==trId,1);
    ti=find([scenario.targets.id]==truthId,1);
    if ~isempty(j)&&~isempty(ti)
        ev=squeeze(trackVel(k,j,:))'; tv=squeeze(localVel(k,ti,:))';
        velErr=norm(ev-tv); tp=squeeze(localPos(k,ti,:))'; s2=dot(tv,tv);
        if s2>0, tt=-dot(tp,tv)/s2; if tt>0, trueCpa=norm(tp+tv*tt); else, trueCpa=norm(tp); end, end
    end
    repeated=(trId==lastTrack)&&(t(k)-lastTime<2.0); wearerMoving=norm(scenario.wearer.velocity0Mps)>0||~isempty(scenario.wearer.yawSegments);
    if truthId==0, cause="A_false_detection";
    elseif ~isempty(j)&&trackTruth(k,j)~=truthId, cause="B_tracking_identity";
    elseif isfinite(velErr)&&velErr>1.0, cause="C_velocity_estimate";
    elseif isfinite(trueCpa)&&trueCpa>cfg.requirements.clearanceM, cause="D_trajectory_prediction";
    elseif repeated, cause="E_repeated_haptic";
    elseif wearerMoving, cause="F_wearer_motion";
    else, cause="D_trajectory_prediction"; end
    events(q)=struct('timeS',t(k),'risk',eventRisk(k),'direction',eventDir(k),'trackId',trId, ...
        'truthId',truthId,'cause',cause,'inferred',true,'predictedCpaM',predCpa(k), ...
        'trueCpaM',trueCpa,'velocityErrorMps',velErr,'repeated',repeated);
    lastTrack=trId; lastTime=t(k);
end
end

function m=calculateMetrics(t,scenario,cfg,lp,firstDetection,predRisk,decisionRisk,event,eventDir,truthId, ...
    posErr,velErr,rangeErr,frames,identitySwitches,initializations,events,elapsed)
dist=squeeze(sqrt(sum(lp.^2,3))); if isvector(dist), dist=dist(:); end
cross=find(any(dist<=cfg.requirements.clearanceM,2),1); if isempty(cross), collisionTime=NaN; else, collisionTime=t(cross); end
hp=find(event,1); if isempty(hp), firstHaptic=NaN; else, firstHaptic=t(hp); end
pw=find(predRisk>0,1); if isempty(pw), firstPred=NaN; else, firstPred=t(pw); end
dw=find(decisionRisk>0,1); if isempty(dw), firstDecision=NaN; else, firstDecision=t(dw); end
if isnan(collisionTime)||isnan(firstHaptic), lead=NaN; else, lead=collisionTime-firstHaptic; end
expected=scenario.expectedCollision; missed=expected&&isnan(firstHaptic); late=expected&&~isnan(firstHaptic)&&lead<cfg.requirements.reactionTimeS;
durationMin=max(t(end),eps)/60; hapticFalse=double(~expected)*sum(event)/durationMin;
predictorFalse=double(~expected)*sum(diff([0;predRisk>0])==1)/durationMin;
decisionFalse=double(~expected)*sum(diff([0;decisionRisk>0])==1)/durationMin;
directionCorrect=NaN;
if ~isempty(hp)&&truthId(hp)>0
    ti=find([scenario.targets.id]==truthId(hp),1); if ~isempty(ti), directionCorrect=double(eventDir(hp)==directionFromPosition(squeeze(lp(hp,ti,:))')); end
end
ghostWarnings=sum(arrayfun(@(e)e.truthId==0,events)); repeatedWarnings=sum(arrayfun(@(e)e.repeated,events));
m=struct('firstDetectionTimeS',firstDetection,'firstPredictorWarningTimeS',firstPred, ...
    'firstDecisionWarningTimeS',firstDecision,'firstHapticEventTimeS',firstHaptic, ...
    'groundTruthBoundaryTimeS',collisionTime,'warningLeadTimeS',lead,'missedWarning',double(missed), ...
    'lateWarning',double(late),'predictorFalseTransitionsPerMinute',predictorFalse, ...
    'decisionFalseTransitionsPerMinute',decisionFalse,'falseWarningsPerMinute',hapticFalse, ...
    'directionCorrect',directionCorrect,'trackingRmseM',rmsOrNaN(posErr),'velocityRmseMps',rmsOrNaN(velErr), ...
    'rangeRmseM',rmsOrNaN(rangeErr),'frameReceiptFraction',mean(frames), ...
    'identitySwitches',identitySwitches,'trackInitializations',initializations, ...
    'ghostWarnings',ghostWarnings,'repeatedWarnings',repeatedWarnings, ...
    'processingTimeMsPerStep',elapsed/numel(t)*1000);
end

function x=rmsOrNaN(v)
if isempty(v), x=NaN; else, x=sqrt(mean(v.^2,'omitnan')); end
end

function d=directionFromPosition(p)
a=rad2deg(atan2(p(1),p(2))); aa=abs(a); if aa<45, d=1; elseif aa>=135, d=3; elseif a>=0, d=2; else, d=4; end
end

function [p,v,yaw,yawRate]=wearerTruth(w,t)
n=numel(t); p=zeros(n,2); v=zeros(n,2); yaw=zeros(n,1); yawRate=zeros(n,1); p(1,:)=w.position0M; v(1,:)=w.velocity0Mps; yaw(1)=w.yaw0Rad;
for k=2:n
    v(k,:)=v(k-1,:); yawRate(k)=yawRate(k-1); q=find(w.velocitySegments(:,1)<=t(k),1,'last'); if ~isempty(q), v(k,:)=w.velocitySegments(q,2:3); end
    q=find(w.yawSegments(:,1)<=t(k),1,'last'); if ~isempty(q), yawRate(k)=w.yawSegments(q,2); end
    p(k,:)=p(k-1,:)+v(k-1,:)*(t(k)-t(k-1)); yaw(k)=yaw(k-1)+yawRate(k-1)*(t(k)-t(k-1));
end
end

function [p,v]=targetTruth(targets,t)
n=numel(t); m=numel(targets); p=zeros(n,m,2); v=zeros(n,m,2);
for j=1:m
    p(1,j,:)=targets(j).position0M; v(1,j,:)=targets(j).velocity0Mps;
    for k=2:n
        vv=squeeze(v(k-1,j,:))'; q=find(targets(j).velocitySegments(:,1)<=t(k),1,'last'); if ~isempty(q), vv=targets(j).velocitySegments(q,2:3); end
        v(k,j,:)=vv; p(k,j,:)=squeeze(p(k-1,j,:))'+squeeze(v(k-1,j,:))'*(t(k)-t(k-1));
    end
end
end

function [lp,lv]=relativeTruth(tp,tv,wp,wv,yaw,yawRate)
[n,m,~]=size(tp); lp=zeros(n,m,2); lv=zeros(n,m,2);
for k=1:n
    R=[cos(yaw(k)) -sin(yaw(k));sin(yaw(k)) cos(yaw(k))];
    for j=1:m
        pr=R*(squeeze(tp(k,j,:))-wp(k,:)'); vr=R*(squeeze(tv(k,j,:))-wv(k,:)');
        lp(k,j,:)=pr; lv(k,j,:)=[vr(1)-yawRate(k)*pr(2);vr(2)+yawRate(k)*pr(1)];
    end
end
end

function det=sensorFrame(localPos,localVel,targets,cfg,coverage)
det=struct('x',{},'y',{},'radial',{},'truthId',{},'trueRange',{}); if isempty(localPos), return; end
if isvector(localPos), localPos=reshape(localPos,1,2); localVel=reshape(localVel,1,2); end
for j=1:size(localPos,1)
    p=localPos(j,:); r=norm(p); b=atan2(p(1),p(2)); inFov=coverage=="full360"||abs(rad2deg(b))<=cfg.radar.horizontalFovDeg/2;
    if r<cfg.radar.minRangeM||r>cfg.radar.maxRangeM||~inFov||rand>cfg.radar.probabilityDetection, continue; end
    rm=max(cfg.radar.minRangeM,r+cfg.radar.rangeStdM*randn); bm=b+deg2rad(cfg.radar.angleStdDeg)*randn;
    radial=dot(localVel(j,:),p/max(r,eps))+cfg.radar.radialVelocityStdMps*randn;
    det(end+1)=struct('x',rm*sin(bm),'y',rm*cos(bm),'radial',radial,'truthId',targets(j).id,'trueRange',r); %#ok<AGROW>
end
if rand<cfg.radar.falseAlarmRateHz/cfg.radar.updateRateHz
    r=cfg.radar.minRangeM+(cfg.radar.maxRangeM-cfg.radar.minRangeM)*rand;
    if coverage=="full360", b=-pi+2*pi*rand; else, b=deg2rad(cfg.radar.horizontalFovDeg)*(rand-0.5); end
    det(end+1)=struct('x',r*sin(b),'y',r*cos(b),'radial',2*randn,'truthId',0,'trueRange',NaN);
end
if numel(det)>cfg.radar.maxTargets, [~,o]=sort(arrayfun(@(d)hypot(d.x,d.y),det)); det=det(o(1:cfg.radar.maxTargets)); end
end
