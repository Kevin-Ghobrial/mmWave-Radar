function study = spideyRunSweeps(outputDir)
%SPIDEYRUNSWEEPS Structured OAT, interaction, and shortlist Monte Carlo study.
if nargin<1
    root=fileparts(fileparts(mfilename('fullpath'))); outputDir=fullfile(root,'results');
end
if ~isfolder(outputDir), mkdir(outputDir); end
cfg0=spideyDefaultConfig(); scenarios=spideyScenarioCatalog();

principal=cell(numel(scenarios),1); rows=repmat(emptyRow(),0,1);
for s=1:numel(scenarios)
    principal{s}=spideyRunScenario(scenarios(s),cfg0,cfg0.simulation.seed+s);
    rows(end+1)=makeRow("baseline",NaN,NaN,"baseline",scenarios(s),0,principal{s},cfg0); %#ok<AGROW>
end

defs={ ...
    'maxRangeM',[2 3 5 8 12 20]; ...
    'horizontalFovDeg',[60 90 120 150 180]; ...
    'updateRateHz',[5 10 20 50 100]; ...
    'rangeStdM',[0.05 0.10 0.25 0.50]; ...
    'angleStdDeg',[1 3 5 10]; ...
    'probabilityDetection',[0.70 0.85 0.95 0.99]; ...
    'maxTargets',[1 3 5 10]; ...
    'latencyS',[0.02 0.08 0.20 0.40]; ...
    'falseAlarmRateHz',[0 0.05 0.20 0.50]; ...
    'frameDropProbability',[0 0.05 0.15 0.30]};
evalScenarios=[1 3 4 6 8 9 11 12]; trials=3;
for d=1:size(defs,1)
    field=defs{d,1}; values=defs{d,2};
    for value=values
        cfg=cfg0; cfg.radar.(field)=value;
        for s=evalScenarios
            for trial=1:trials
                seed=cfg0.simulation.seed+100000*d+1000*round(value*100)+100*s+trial;
                r=spideyRunScenario(scenarios(s),cfg,seed);
                rows(end+1)=makeRow(string(field),value,NaN,"",scenarios(s),trial,r,cfg); %#ok<AGROW>
            end
        end
    end
end

% Focused FOV/angular-error interaction for directional evidence.
for fov=[60 90 120 150 180]
    for angle=[1 3 5 10]
        cfg=cfg0; cfg.radar.horizontalFovDeg=fov; cfg.radar.angleStdDeg=angle;
        for s=[8 9]
            for trial=1:3
                seed=cfg0.simulation.seed+700000+1000*fov+100*angle+10*s+trial;
                r=spideyRunScenario(scenarios(s),cfg,seed);
                rows(end+1)=makeRow("fov_angle",fov,angle,"",scenarios(s),trial,r,cfg); %#ok<AGROW>
            end
        end
    end
end

% Shortlisted system configurations, repeated enough to show variability.
candidates=[ ...
    candidate("Low power",5,90,10,0.25,5,0.85,3,0.20); ...
    candidate("Balanced",8,120,20,0.10,3,0.95,5,0.08); ...
    candidate("Wide coverage",8,150,20,0.10,3,0.95,5,0.10); ...
    candidate("High performance",12,150,50,0.05,1,0.99,10,0.04)];
candidateScenarios=[1 2 3 4 5 6 8 9 11 12 15];
for c=1:numel(candidates)
    cfg=cfg0; names=fieldnames(candidates(c).radar);
    for k=1:numel(names), cfg.radar.(names{k})=candidates(c).radar.(names{k}); end
    for s=candidateScenarios
        for trial=1:8
            seed=cfg0.simulation.seed+900000+10000*c+100*s+trial;
            r=spideyRunScenario(scenarios(s),cfg,seed);
            rows(end+1)=makeRow("candidate",c,NaN,candidates(c).name,scenarios(s),trial,r,cfg); %#ok<AGROW>
        end
    end
end

detailed=struct2table(rows);
summary=summarizeStudy(detailed);
principalTable=detailed(detailed.experiment=="baseline",:);
writetable(detailed,fullfile(outputDir,'experiment_trials.csv'));
writetable(summary,fullfile(outputDir,'experiment_summary.csv'));
writetable(principalTable,fullfile(outputDir,'principal_scenarios.csv'));
save(fullfile(outputDir,'spideysense_study.mat'),'principal','detailed','summary','candidates','cfg0','scenarios','-v7.3');
study=struct('principal',{principal},'detailed',detailed,'summary',summary, ...
    'candidates',candidates,'scenarioCount',numel(scenarios),'experimentCount',height(detailed));
end

function c=candidate(name,range,fov,rate,rangeStd,angleStd,pd,maxTargets,latency)
c=struct('name',string(name),'radar',struct('maxRangeM',range,'horizontalFovDeg',fov, ...
    'updateRateHz',rate,'rangeStdM',rangeStd,'angleStdDeg',angleStd, ...
    'probabilityDetection',pd,'maxTargets',maxTargets,'latencyS',latency));
end

function r=emptyRow()
r=struct('experiment',"",'parameterValue',NaN,'secondaryValue',NaN,'candidateName',"", ...
    'scenarioId',"",'scenarioName',"",'trial',0,'isCollision',false, ...
    'firstDetectionTimeS',NaN,'firstWarningTimeS',NaN,'groundTruthBoundaryTimeS',NaN, ...
    'warningLeadTimeS',NaN,'missedWarning',NaN,'lateWarning',NaN, ...
    'falseAlarmsPerMinute',NaN,'directionCorrect',NaN,'trackingRmseM',NaN, ...
    'velocityRmseMps',NaN,'rangeRmseM',NaN,'frameReceiptFraction',NaN, ...
    'processingAndAlertLatencyS',NaN,'maxRangeM',NaN,'horizontalFovDeg',NaN, ...
    'updateRateHz',NaN,'rangeStdM',NaN,'angleStdDeg',NaN, ...
    'probabilityDetection',NaN,'maxTargets',NaN,'radarLatencyS',NaN);
end

function row=makeRow(exp,value,secondary,candidateName,s,trial,result,cfg)
row=emptyRow(); row.experiment=string(exp); row.parameterValue=value; row.secondaryValue=secondary;
row.candidateName=string(candidateName); row.scenarioId=s.id; row.scenarioName=s.name;
row.trial=trial; row.isCollision=s.expectedCollision; m=result.metrics; mn=fieldnames(m);
for k=1:numel(mn), row.(mn{k})=m.(mn{k}); end
row.maxRangeM=cfg.radar.maxRangeM; row.horizontalFovDeg=cfg.radar.horizontalFovDeg;
row.updateRateHz=cfg.radar.updateRateHz; row.rangeStdM=cfg.radar.rangeStdM;
row.angleStdDeg=cfg.radar.angleStdDeg; row.probabilityDetection=cfg.radar.probabilityDetection;
row.maxTargets=cfg.radar.maxTargets; row.radarLatencyS=cfg.radar.latencyS;
end

function summary=summarizeStudy(t)
valueForGroup=t.parameterValue; valueForGroup(isnan(valueForGroup))=-9999;
secondaryForGroup=t.secondaryValue; secondaryForGroup(isnan(secondaryForGroup))=-9999;
[g,experiment,value,secondary,candidate]=findgroups(t.experiment,valueForGroup,secondaryForGroup,t.candidateName);
lead=splitapply(@collisionMean,t.isCollision,t.warningLeadTimeS,g);
missed=splitapply(@collisionMean,t.isCollision,t.missedWarning,g);
late=splitapply(@collisionMean,t.isCollision,t.lateWarning,g);
falseRate=splitapply(@noncollisionMean,t.isCollision,t.falseAlarmsPerMinute,g);
direction=splitapply(@collisionMean,t.isCollision,t.directionCorrect,g);
track=splitapply(@meanOmitNaN,t.trackingRmseM,g);
velocity=splitapply(@meanOmitNaN,t.velocityRmseMps,g);
range=splitapply(@meanOmitNaN,t.rangeRmseM,g);
success=splitapply(@timelyFraction,t.isCollision,t.missedWarning,t.lateWarning,g);
trials=splitapply(@numel,t.trial,g);
summary=table(experiment,value,secondary,candidate,trials,lead,success,missed,late,falseRate, ...
    direction,track,velocity,range,'VariableNames',{'experiment','parameterValue', ...
    'secondaryValue','candidateName','trialCount','meanLeadTimeS','timelyWarningFraction', ...
    'missedWarningRate','lateWarningRate','falseAlarmsPerMinute','directionalAccuracy', ...
    'trackingRmseM','velocityRmseMps','rangeRmseM'});
summary.parameterValue(summary.parameterValue==-9999)=NaN;
summary.secondaryValue(summary.secondaryValue==-9999)=NaN;
end

function y=meanOmitNaN(x)
if all(isnan(x)), y=NaN; else, y=mean(x,'omitnan'); end
end

function y=timelyFraction(isCollision,missed,late)
use=logical(isCollision); if ~any(use), y=NaN; else, y=mean(missed(use)==0 & late(use)==0); end
end

function y=collisionMean(isCollision,x)
use=logical(isCollision); if ~any(use) || all(isnan(x(use))), y=NaN; else, y=mean(x(use),'omitnan'); end
end

function y=noncollisionMean(isCollision,x)
use=~logical(isCollision); if ~any(use) || all(isnan(x(use))), y=NaN; else, y=mean(x(use),'omitnan'); end
end
