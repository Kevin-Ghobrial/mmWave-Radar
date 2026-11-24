function modelPath = spideyBuildModel()
%SPIDEYBUILDMODEL Regenerate the executable Simulink architecture.
% The model is a deterministic single-target demonstration of the same stage
% contracts used by the multi-target MATLAB experiment pipeline.

root=fileparts(fileparts(mfilename('fullpath'))); modelDir=fullfile(root,'models');
if ~isfolder(modelDir), mkdir(modelDir); end
model='SpideySense_RadarSpecStudy'; modelPath=fullfile(modelDir,[model '.slx']);
if bdIsLoaded(model), close_system(model,0); end
if isfile(modelPath), delete(modelPath); end
new_system(model); open_system(model);

add_block('simulink/Sources/From Workspace',[model '/Ground Truth Input'], ...
    'VariableName','spideyModelInput','Interpolate','on','Position',[30 155 155 195]);
stages={ ...
    'Scenario Generator','spideyModelScenario(u)'; ...
    'Configurable Radar Sensor','spideyModelSensor(u)'; ...
    'Target Tracking','spideyModelTracker(u)'; ...
    'Wearer Motion Compensation','spideyModelMotionCompensation(u)'; ...
    'Collision Prediction','spideyModelCollision(u)'; ...
    'Threat Decision','spideyModelThreatDecision(u)'; ...
    'Directional Haptic Feedback','spideyModelHaptic(u)'; ...
    'Metrics and Logging','spideyModelMetrics(u)'};
x=210;
for i=1:size(stages,1)
    makeStage(model,stages{i,1},stages{i,2},[x 135 x+165 215]); x=x+220;
end
add_block('simulink/Sinks/To Workspace',[model '/Pipeline Output'], ...
    'VariableName','spideyModelOutput','SaveFormat','Structure With Time', ...
    'Position',[x 150 x+110 190]);
add_line(model,'Ground Truth Input/1','Scenario Generator/1','autorouting','on');
for i=1:size(stages,1)-1, add_line(model,[stages{i,1} '/1'],[stages{i+1,1} '/1'],'autorouting','on'); end
add_line(model,'Metrics and Logging/1','Pipeline Output/1','autorouting','on');

dirs={'Front','Right','Rear','Left'};
motorX=x-350;
for d=1:4
    yy=285+(d-1)*70;
    add_block(findLibraryBlock('^Fcn$'),[model '/' dirs{d} ' Motor Select'], ...
        'Expr',sprintf('u(10)*(u(9)==%d)',d),'Position',[motorX yy motorX+140 yy+35]);
    add_block('simulink/Sinks/To Workspace',[model '/' dirs{d} ' Motor Command'], ...
        'VariableName',['motor' dirs{d}],'SaveFormat','Structure With Time', ...
        'Position',[motorX+205 yy motorX+335 yy+35]);
    add_line(model,'Directional Haptic Feedback/1',[dirs{d} ' Motor Select/1'],'autorouting','on');
    add_line(model,[dirs{d} ' Motor Select/1'],[dirs{d} ' Motor Command/1'],'autorouting','on');
end
set_param(model,'Solver','FixedStepDiscrete','FixedStep','0.02','StopTime','7');
Simulink.BlockDiagram.arrangeSystem(model);
save_system(model,modelPath); close_system(model,0);
end

function makeStage(model,name,expression,pos)
add_block('simulink/Ports & Subsystems/Subsystem',[model '/' name],'Position',pos);
delete_line([model '/' name],'In1/1','Out1/1');
set_param([model '/' name '/In1'],'Position',[30 48 60 62]);
set_param([model '/' name '/Out1'],'Position',[245 48 275 62]);
add_block(findLibraryBlock('Interpreted MATLAB.*Function'), ...
    [model '/' name '/Stage Algorithm'],'MATLABFcn',expression, ...
    'OutputDimensions','[10]','Position',[95 30 205 80]);
add_line([model '/' name],'In1/1','Stage Algorithm/1','autorouting','on');
add_line([model '/' name],'Stage Algorithm/1','Out1/1','autorouting','on');
end

function path=findLibraryBlock(namePattern)
load_system('simulink'); paths=find_system('simulink','LookUnderMasks','all', ...
    'FollowLinks','on','MatchFilter',@Simulink.match.allVariants, ...
    'RegExp','on','Name',namePattern);
assert(~isempty(paths),'Required Simulink library block was not found: %s',namePattern);
path=paths{1};
end
