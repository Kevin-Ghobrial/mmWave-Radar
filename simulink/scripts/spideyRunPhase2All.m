function summary = spideyRunPhase2All(rebuildModel)
%SPIDEYRUNPHASE2ALL Reproduce the complete Phase 2 study and evidence.
if nargin<1, rebuildModel=false; end
root=fileparts(fileparts(mfilename('fullpath')));
repo=fileparts(root);
spideySetupEnvironment(repo);

if rebuildModel
    spideyBuildModel();
end

outputDir=fullfile(root,'results','phase2');
study=spideyRunPhase2Study(outputDir);
tests=run_spideysense_phase2_tests(outputDir);
figures=spideyGeneratePhase2Figures(fullfile(outputDir,'phase2_study.mat'), ...
    fullfile(outputDir,'figures'));

summary=struct('executedExperiments',study.tuningTrialCount+study.trialCount, ...
    'tuningTrials',study.tuningTrialCount,'evaluationTrials',study.trialCount, ...
    'testsPassed',sum(tests.passed),'testsRun',height(tests), ...
    'figureCount',numel(figures),'study',study);
disp(summary);
end
