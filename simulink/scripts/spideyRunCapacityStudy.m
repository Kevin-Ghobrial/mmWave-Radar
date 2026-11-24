function T = spideyRunCapacityStudy(outputDir)
%SPIDEYRUNCAPACITYSTUDY Measure simultaneous truth-target track coverage.
if nargin<1, outputDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results'); end
cfg0=spideyDefaultConfig(); cfg0.radar.falseAlarmRateHz=0.3;
sc=spideyScenarioCatalog(); s=sc(11); capacities=[1 3 5 10]; trials=20;
capacity=zeros(numel(capacities)*trials,1); trial=zeros(size(capacity));
meanTruthCoverage=zeros(size(capacity)); warningLeadTimeS=zeros(size(capacity));
row=0;
for c=capacities
    cfg=cfg0; cfg.radar.maxTargets=c;
    for q=1:trials
        row=row+1; r=spideyRunScenario(s,cfg,810000+c*100+q);
        coverage=zeros(numel(r.time),1);
        for k=1:numel(r.time)
            ids=unique(r.tracks.truthLabelForMetrics(k,r.tracks.valid(k,:)));
            ids=ids(ids>0); coverage(k)=numel(ids)/numel(s.targets);
        end
        use=r.time>=1 & any(sqrt(sum(r.truth.localPositionM.^2,3))<=cfg.radar.maxRangeM,2);
        capacity(row)=c; trial(row)=q; meanTruthCoverage(row)=mean(coverage(use));
        warningLeadTimeS(row)=r.metrics.warningLeadTimeS;
    end
end
T=table(capacity,trial,meanTruthCoverage,warningLeadTimeS);
writetable(T,fullfile(outputDir,'target_capacity_trials.csv'));
[g,c]=findgroups(T.capacity); S=table(c,splitapply(@mean,T.meanTruthCoverage,g), ...
    splitapply(@mean,T.warningLeadTimeS,g),'VariableNames',{'capacity','meanTruthCoverage','meanWarningLeadTimeS'});
writetable(S,fullfile(outputDir,'target_capacity_summary.csv')); disp(S);
end
