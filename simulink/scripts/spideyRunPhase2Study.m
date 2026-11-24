function study = spideyRunPhase2Study(outputDir)
%SPIDEYRUNPHASE2STUDY Tune on a development split, then lock and evaluate.
if nargin<1, outputDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results','phase2'); end
if ~isfolder(outputDir), mkdir(outputDir); end
scenarios=spideyPhase2Scenarios(); variants=["A","B","C","D"];

% Tuning cases are disjoint from the reported holdout subset.
tuningIdx=[1 4 5 7 12 14 16 17 19 22];
holdoutIdx=setdiff(1:numel(scenarios),tuningIdx);
tuneRows=repmat(tuneTemplate(),0,1); combo=0;
for sigma=[1.0 1.5 2.0]
    for confirm=[2 3]
        for repeatHz=[0.25 0.5]
            combo=combo+1; falseRates=[]; timely=[]; leads=[];
            for s=tuningIdx
                for trial=1:2
                    cfg=spideyPhase2Config('D'); cfg.phase2.predictor.cpaCertaintySigma=sigma;
                    cfg.phase2.decision.confirmFrames=confirm; cfg.phase2.haptic.maxRepeatRateHz=repeatHz;
                    seed=120000+1000*combo+100*s+trial; r=spideyRunScenarioVariant(scenarios(s),cfg,seed);
                    if scenarios(s).expectedCollision
                        timely(end+1)=r.metrics.missedWarning==0&&r.metrics.lateWarning==0; %#ok<AGROW>
                        leads(end+1)=r.metrics.warningLeadTimeS; %#ok<AGROW>
                    else, falseRates(end+1)=r.metrics.falseWarningsPerMinute; end %#ok<AGROW>
                end
            end
            tuneRows(end+1)=struct('combo',combo,'cpaSigma',sigma,'decisionConfirmFrames',confirm, ...
                'maxRepeatRateHz',repeatHz,'falseWarningsPerMinute',mean(falseRates), ...
                'timelyWarningRate',mean(timely),'meanLeadTimeS',mean(leads,'omitnan')); %#ok<AGROW>
        end
    end
end
tuning=struct2table(tuneRows); feasible=tuning.timelyWarningRate>=0.95;
if any(feasible)
    candidates=find(feasible); [~,q]=min(tuning.falseWarningsPerMinute(candidates)-0.01*tuning.meanLeadTimeS(candidates)); bestRow=candidates(q);
else
    [~,bestRow]=max(tuning.timelyWarningRate-0.001*tuning.falseWarningsPerMinute);
end
selected=tuning(bestRow,:); writetable(tuning,fullfile(outputDir,'phase2_tuning_results.csv'));

mainRows=repmat(rowTemplate(),0,1); eventRows=repmat(eventTemplate(),0,1); representative=struct();
mainSeeds=2101:2108;
for v=variants
    for s=1:numel(scenarios)
        for trial=1:numel(mainSeeds)
            cfg=lockedConfig(v,selected); seed=mainSeeds(trial)+100*s;
            r=spideyRunScenarioVariant(scenarios(s),cfg,seed);
            mainRows(end+1)=makeRow("main",v,"High performance",scenarios(s),trial,seed,r); %#ok<AGROW>
            if ~scenarios(s).expectedCollision, eventRows=appendEvents(eventRows,"main",v,scenarios(s),trial,seed,r); end
            if trial==1&&ismember(s,[1 4 5 14 15 23])
                key=matlab.lang.makeValidName(char(v+"_"+scenarios(s).id)); representative.(key)=r;
            end
        end
    end
end

% Smaller cross-configuration stress experiment with identical seeds.
stressIdx=[1 3 4 5 6 11 12 14 15 23]; stressSeeds=3101:3103;
configNames=["High performance","Balanced","Noisy dropout"];
for configName=configNames
    for v=variants
        for s=stressIdx
            for trial=1:numel(stressSeeds)
                cfg=lockedConfig(v,selected); cfg=applyRadarConfig(cfg,configName);
                seed=stressSeeds(trial)+100*s; r=spideyRunScenarioVariant(scenarios(s),cfg,seed);
                mainRows(end+1)=makeRow("radar_stress",v,configName,scenarios(s),trial,seed,r); %#ok<AGROW>
                if ~scenarios(s).expectedCollision, eventRows=appendEvents(eventRows,"radar_stress",v,scenarios(s),trial,seed,r); end
            end
        end
    end
end

trials=struct2table(mainRows); events=struct2table(eventRows);
mainSummary=summarizeVariants(trials(trials.dataset=="main",:),"all");
holdoutIds=[scenarios(holdoutIdx).id]; holdout=trials(trials.dataset=="main"&ismember(trials.scenarioId,holdoutIds),:);
holdoutSummary=summarizeVariants(holdout,"holdout");
variantSummary=[mainSummary;holdoutSummary];
scenarioSummary=summarizeScenarios(trials(trials.dataset=="main",:));
radarSummary=summarizeRadar(trials(trials.dataset=="radar_stress",:));

writetable(trials,fullfile(outputDir,'phase2_trials.csv'));
writetable(events,fullfile(outputDir,'phase2_false_warning_events.csv'));
writetable(variantSummary,fullfile(outputDir,'phase2_variant_summary.csv'));
writetable(scenarioSummary,fullfile(outputDir,'phase2_scenario_summary.csv'));
writetable(radarSummary,fullfile(outputDir,'phase2_radar_config_summary.csv'));
save(fullfile(outputDir,'phase2_study.mat'),'trials','events','variantSummary','scenarioSummary', ...
    'radarSummary','tuning','selected','representative','scenarios','tuningIdx','holdoutIdx','-v7.3');
study=struct('trialCount',height(trials),'tuningTrialCount',12*numel(tuningIdx)*2, ...
    'variantSummary',variantSummary,'scenarioSummary',scenarioSummary,'radarSummary',radarSummary, ...
    'selected',selected,'eventCount',height(events));
disp(selected); disp(variantSummary);
end

function cfg=lockedConfig(v,selected)
cfg=spideyPhase2Config(v);
if v=="D"
    cfg.phase2.predictor.cpaCertaintySigma=selected.cpaSigma;
    cfg.phase2.decision.confirmFrames=selected.decisionConfirmFrames;
    cfg.phase2.haptic.maxRepeatRateHz=selected.maxRepeatRateHz;
end
end

function cfg=applyRadarConfig(cfg,name)
if name=="Balanced"
    cfg.radar.maxRangeM=8; cfg.radar.horizontalFovDeg=120; cfg.radar.updateRateHz=20;
    cfg.radar.rangeStdM=.10; cfg.radar.angleStdDeg=3; cfg.radar.probabilityDetection=.95;
    cfg.radar.maxTargets=5; cfg.radar.latencyS=.08;
elseif name=="Noisy dropout"
    cfg.radar.rangeStdM=.25; cfg.radar.angleStdDeg=5; cfg.radar.probabilityDetection=.85;
    cfg.radar.frameDropProbability=.15; cfg.radar.latencyS=.12;
end
end

function x=tuneTemplate()
x=struct('combo',0,'cpaSigma',0,'decisionConfirmFrames',0,'maxRepeatRateHz',0, ...
    'falseWarningsPerMinute',0,'timelyWarningRate',0,'meanLeadTimeS',0);
end

function x=rowTemplate()
x=struct('dataset',"",'variant',"",'radarConfig',"",'scenarioId',"",'scenarioName',"", ...
    'trial',0,'seed',0,'isCollision',false,'durationS',0,'firstDetectionTimeS',NaN, ...
    'firstPredictorWarningTimeS',NaN,'firstDecisionWarningTimeS',NaN,'firstHapticEventTimeS',NaN, ...
    'groundTruthBoundaryTimeS',NaN,'warningLeadTimeS',NaN,'missedWarning',0,'lateWarning',0, ...
    'predictorFalseTransitionsPerMinute',0,'decisionFalseTransitionsPerMinute',0, ...
    'falseWarningsPerMinute',0,'directionCorrect',NaN,'trackingRmseM',NaN,'velocityRmseMps',NaN, ...
    'rangeRmseM',NaN,'frameReceiptFraction',0,'identitySwitches',0,'trackInitializations',0, ...
    'ghostWarnings',0,'repeatedWarnings',0,'processingTimeMsPerStep',0);
end

function row=makeRow(dataset,v,radarConfig,s,trial,seed,r)
row=rowTemplate(); row.dataset=dataset; row.variant=v; row.radarConfig=radarConfig;
row.scenarioId=s.id; row.scenarioName=s.name; row.trial=trial; row.seed=seed;
row.isCollision=s.expectedCollision; row.durationS=s.durationS; f=fieldnames(r.metrics);
for k=1:numel(f), row.(f{k})=r.metrics.(f{k}); end
end

function x=eventTemplate()
x=struct('dataset',"",'variant',"",'scenarioId',"",'trial',0,'seed',0,'timeS',0, ...
    'risk',0,'direction',0,'trackId',0,'truthId',0,'cause',"",'inferred',true, ...
    'predictedCpaM',NaN,'trueCpaM',NaN,'velocityErrorMps',NaN,'repeated',false);
end

function rows=appendEvents(rows,dataset,v,s,trial,seed,r)
for k=1:numel(r.events)
    e=r.events(k); rows(end+1)=struct('dataset',dataset,'variant',v,'scenarioId',s.id, ...
        'trial',trial,'seed',seed,'timeS',e.timeS,'risk',e.risk,'direction',e.direction, ...
        'trackId',e.trackId,'truthId',e.truthId,'cause',e.cause,'inferred',e.inferred, ...
        'predictedCpaM',e.predictedCpaM,'trueCpaM',e.trueCpaM, ...
        'velocityErrorMps',e.velocityErrorMps,'repeated',e.repeated); %#ok<AGROW>
end
end

function S=summarizeVariants(T,splitName)
variants=unique(T.variant,'stable'); rows=repmat(summaryTemplate(),numel(variants),1);
for i=1:numel(variants)
    q=T(T.variant==variants(i),:); rows(i)=summaryRow(q,variants(i),splitName,"All");
end
S=struct2table(rows);
end

function x=summaryTemplate()
x=struct('split',"",'variant',"",'radarConfig',"",'trialCount',0,'collisionTrialCount',0, ...
    'nonCollisionTrialCount',0,'falseWarningsPerMinute',NaN,'falseWarningsCiLow',NaN, ...
    'falseWarningsCiHigh',NaN,'predictorFalseTransitionsPerMinute',NaN, ...
    'timelyWarningRate',NaN,'timelyCiLow',NaN,'timelyCiHigh',NaN,'missedWarningRate',NaN, ...
    'lateWarningRate',NaN,'meanWarningLeadTimeS',NaN,'leadCiLow',NaN,'leadCiHigh',NaN, ...
    'directionAccuracy',NaN,'trackingRmseM',NaN,'velocityRmseMps',NaN,'processingTimeMsPerStep',NaN);
end

function row=summaryRow(q,v,splitName,radarConfig)
row=summaryTemplate(); row.split=splitName; row.variant=v; row.radarConfig=radarConfig;
coll=q(q.isCollision,:); non=q(~q.isCollision,:); row.trialCount=height(q);
row.collisionTrialCount=height(coll); row.nonCollisionTrialCount=height(non);
[row.falseWarningsPerMinute,row.falseWarningsCiLow,row.falseWarningsCiHigh]=meanCi(non.falseWarningsPerMinute);
row.predictorFalseTransitionsPerMinute=mean(non.predictorFalseTransitionsPerMinute,'omitnan');
timely=coll.missedWarning==0&coll.lateWarning==0; row.timelyWarningRate=mean(timely);
[row.timelyCiLow,row.timelyCiHigh]=wilson(sum(timely),numel(timely));
row.missedWarningRate=mean(coll.missedWarning); row.lateWarningRate=mean(coll.lateWarning);
[row.meanWarningLeadTimeS,row.leadCiLow,row.leadCiHigh]=meanCi(coll.warningLeadTimeS);
row.directionAccuracy=mean(q.directionCorrect,'omitnan'); row.trackingRmseM=mean(q.trackingRmseM,'omitnan');
row.velocityRmseMps=mean(q.velocityRmseMps,'omitnan'); row.processingTimeMsPerStep=mean(q.processingTimeMsPerStep,'omitnan');
end

function S=summarizeScenarios(T)
[g,v,s,n,c]=findgroups(T.variant,T.scenarioId,T.scenarioName,T.isCollision);
falseRate=splitapply(@mean,T.falseWarningsPerMinute,g);
timely=splitapply(@timelyMean,T.isCollision,T.missedWarning,T.lateWarning,g);
lead=splitapply(@meanOmit,T.warningLeadTimeS,g); track=splitapply(@meanOmit,T.trackingRmseM,g);
S=table(v,s,n,c,splitapply(@numel,T.trial,g),falseRate,timely,lead,track, ...
    'VariableNames',{'variant','scenarioId','scenarioName','isCollision','trialCount','falseWarningsPerMinute', ...
    'timelyWarningRate','meanWarningLeadTimeS','trackingRmseM'});
end

function S=summarizeRadar(T)
[g,v,c]=findgroups(T.variant,T.radarConfig); rows=repmat(summaryTemplate(),max(g),1);
for i=1:max(g), rows(i)=summaryRow(T(g==i,:),v(i),"radar_stress",c(i)); end
S=struct2table(rows);
end

function y=timelyMean(isCollision,missed,late)
use=logical(isCollision); if any(use), y=mean(missed(use)==0&late(use)==0); else, y=NaN; end
end

function y=meanOmit(x)
if all(isnan(x)), y=NaN; else, y=mean(x,'omitnan'); end
end

function [m,lo,hi]=meanCi(x)
x=x(isfinite(x)); if isempty(x), m=NaN;lo=NaN;hi=NaN;return; end
m=mean(x); if numel(x)<2, lo=m;hi=m;else, h=1.96*std(x)/sqrt(numel(x));lo=m-h;hi=m+h;end
end

function [lo,hi]=wilson(k,n)
if n==0, lo=NaN;hi=NaN;return; end
z=1.96; p=k/n; d=1+z^2/n; c=(p+z^2/(2*n))/d; h=z*sqrt(p*(1-p)/n+z^2/(4*n^2))/d; lo=c-h;hi=c+h;
end
