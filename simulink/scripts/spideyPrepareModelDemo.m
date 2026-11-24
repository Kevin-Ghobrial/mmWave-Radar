function inputData = spideyPrepareModelDemo(scenarioId,variant)
%SPIDEYPREPAREMODELDEMO Create deterministic input matrix for saved model.
if nargin<1, scenarioId="walk_toward"; end
if nargin<2, variant="D"; end
spideySetupEnvironment();
cfg=spideyPhase2Config(variant); scenarios=spideyPhase2Scenarios();
idx=find([scenarios.id]==string(scenarioId),1); assert(~isempty(idx),'Unknown scenario ID.');
s=scenarios(idx); t=(0:cfg.simulation.dt:s.durationS)';
% Integrate the first target and wearer for the executable single-track model demo.
tp=s.targets(1).position0M+t.*s.targets(1).velocity0Mps;
wp=s.wearer.position0M+t.*s.wearer.velocity0Mps;
rel=tp-wp; relv=repmat(s.targets(1).velocity0Mps-s.wearer.velocity0Mps,numel(t),1);
yawRate=zeros(size(t));
if ~isempty(s.wearer.yawSegments)
    for k=1:numel(t)
        j=find(s.wearer.yawSegments(:,1)<=t(k),1,'last');
        if ~isempty(j), yawRate(k)=s.wearer.yawSegments(j,2); end
    end
end
values=[t rel relv yawRate ones(size(t)) zeros(numel(t),3)];
inputData=[t values]; % first column is From Workspace time; values contain time again.
assignin('base','spideyModelInput',inputData);
assignin('base','spideyModelConfig',cfg);
end
