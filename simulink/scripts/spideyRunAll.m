function summary = spideyRunAll(rebuildModel)
%SPIDEYRUNALL Reproduce model execution, tests, studies, and figures.
if nargin<1, rebuildModel=false; end
root=fileparts(fileparts(mfilename('fullpath')));
spideySetupEnvironment();
if rebuildModel || ~isfile(fullfile(root,'models','SpideySense_RadarSpecStudy.slx'))
    spideyBuildModel();
end
spideyPrepareModelDemo('walk_toward');
modelPath=fullfile(root,'models','SpideySense_RadarSpecStudy.slx'); load_system(modelPath);
modelOutput=sim('SpideySense_RadarSpecStudy'); %#ok<NASGU>
testResults=run_spideysense_tests(fullfile(root,'results'));
study=spideyRunSweeps(fullfile(root,'results'));
capacity=spideyRunCapacityStudy(fullfile(root,'results'));
figureFiles=spideyGenerateFigures(fullfile(root,'results','spideysense_study.mat'), ...
    fullfile(root,'results','figures'));
summary=struct('modelPath',modelPath,'testsPassed',sum(testResults.passed), ...
    'testCount',height(testResults),'scenarioCount',study.scenarioCount, ...
    'experimentTrials',study.experimentCount+height(capacity), ...
    'figureCount',numel(figureFiles));
disp(summary);
end
