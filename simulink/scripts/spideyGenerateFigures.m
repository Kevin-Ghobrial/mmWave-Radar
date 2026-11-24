function files = spideyGenerateFigures(studyFile,figureDir)
%SPIDEYGENERATEFIGURES Export study evidence as labeled PNGs plus one GIF.
if nargin<1
    root=fileparts(fileparts(mfilename('fullpath'))); studyFile=fullfile(root,'results','spideysense_study.mat');
end
if nargin<2, figureDir=fullfile(fileparts(studyFile),'figures'); end
if ~isfolder(figureDir), mkdir(figureDir); end
S=load(studyFile,'principal','detailed','summary'); principal=S.principal; summary=S.summary;
files=strings(0,1);

% Multiple-target animation and final frame.
r=principal{11}; f=figure('Visible','off','Color','w','Position',[100 100 720 620]);
gifFile=fullfile(figureDir,'top_down_animation.gif'); frameFile=[tempname '.png'];
idx=unique(round(linspace(1,numel(r.time),28)));
for q=1:numel(idx)
    k=idx(q); clf(f); hold on; grid on; axis equal;
    plot(0,0,'kp','MarkerFaceColor',[0.2 0.2 0.2],'MarkerSize',15);
    colors=lines(size(r.truth.localPositionM,2));
    for j=1:size(r.truth.localPositionM,2)
        p=reshape(r.truth.localPositionM(1:k,j,:),k,2);
        plot(p(:,1),p(:,2),'-','Color',colors(j,:),'LineWidth',1.4);
        plot(p(end,1),p(end,2),'o','Color',colors(j,:),'MarkerFaceColor',colors(j,:));
    end
    est=squeeze(r.tracks.positionM(k,:,:)); valid=all(isfinite(est),2);
    plot(est(valid,1),est(valid,2),'kx','LineWidth',1.8,'MarkerSize',9);
    xlim([-10 10]); ylim([-3 12]); xlabel('Right, X (m)'); ylabel('Forward, Y (m)');
    title(sprintf('Multiple targets: truth and tracks, t = %.1f s',r.time(k)));
    legend('Wearer','Truth trajectories','Truth targets','Estimated tracks','Location','southoutside');
    exportgraphics(f,frameFile,'Resolution',90); [A,map]=rgb2ind(imread(frameFile),256);
    if q==1, imwrite(A,map,gifFile,'gif','LoopCount',inf,'DelayTime',0.12);
    else, imwrite(A,map,gifFile,'gif','WriteMode','append','DelayTime',0.12); end
end
delete(frameFile); png=fullfile(figureDir,'top_down_multiple_targets.png'); exportgraphics(f,png,'Resolution',160);
files(end+1:end+2)=[string(gifFile);string(png)]; close(f);

% Ground truth versus estimated trajectory and predicted path.
r=principal{1}; f=newFigure(); hold on; grid on; axis equal;
p=squeeze(r.truth.localPositionM(:,1,:)); plot(p(:,1),p(:,2),'k-','LineWidth',2);
for j=1:size(r.tracks.positionM,2)
    e=squeeze(r.tracks.positionM(:,j,:)); plot(e(:,1),e(:,2),'.','Color',[0.1 0.45 0.85]);
end
w=find(r.warning.risk>0,1);
if ~isempty(w)
    j=find(r.tracks.id(w,:)==r.warning.trackId(w),1); ep=squeeze(r.tracks.positionM(w,j,:))'; ev=squeeze(r.tracks.velocityMps(w,j,:))';
    tau=linspace(0,r.config.collision.predictionHorizonS,30)'; pred=ep+tau.*ev;
    plot(pred(:,1),pred(:,2),'r--','LineWidth',1.8);
end
viscirclesCompat(0,0,r.config.collision.warningClearanceM);
xlabel('Right, X (m)'); ylabel('Forward, Y (m)'); title('Ground truth, tracked trajectory, and predicted collision path');
legend('Ground truth','Estimated track','Predicted path','Warning clearance','Location','best');
files(end+1)=saveFigure(f,figureDir,'trajectory_truth_estimate.png');

f=newFigure(); stairs(r.time,r.warning.risk,'LineWidth',1.7); grid on; ylim([-0.1 3.2]); yticks(0:3);
yticklabels({'None','Moderate','High','Critical'}); xlabel('Time (s)'); ylabel('Risk class');
title('Collision risk over time: walking target'); files(end+1)=saveFigure(f,figureDir,'risk_over_time.png');

f=newFigure(); plot(r.time,[r.haptic.front r.haptic.right r.haptic.rear r.haptic.left],'LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Normalized virtual command'); title('Four independent haptic motor commands');
legend('Front','Right','Rear','Left','Location','best'); files(end+1)=saveFigure(f,figureDir,'motor_signals.png');

files(end+1)=metricLine(summary,"maxRangeM",'Maximum detection range (m)','Mean warning lead time (s)', ...
    'Warning lead time versus radar range','meanLeadTimeS',figureDir,'warning_lead_vs_range.png');
files(end+1)=metricLine(summary,"updateRateHz",'Radar measurement rate (Hz)','Mean warning lead time (s)', ...
    'Warning lead time versus measurement rate','meanLeadTimeS',figureDir,'warning_lead_vs_update_frequency.png');
files(end+1)=metricLine(summary,"rangeStdM",'Range error standard deviation (m)','False alarms per minute', ...
    'False alarms versus range measurement noise','falseAlarmsPerMinute',figureDir,'false_alarm_vs_range_noise.png');
files(end+1)=metricLine(summary,"probabilityDetection",'Probability of detection','Missed-warning rate', ...
    'Missed warnings versus detection probability','missedWarningRate',figureDir,'missed_warning_vs_detection_probability.png');

sub=summary(summary.experiment=="fov_angle",:); f=newFigure(); fovs=unique(sub.parameterValue); angles=unique(sub.secondaryValue);
Z=nan(numel(angles),numel(fovs));
for i=1:numel(angles), for j=1:numel(fovs)
    row=sub(sub.parameterValue==fovs(j)&sub.secondaryValue==angles(i),:);
    if ~isempty(row), Z(i,j)=row.directionalAccuracy(1); end
end, end
imagesc(fovs,angles,Z,[0 1]); set(gca,'YDir','normal'); colorbar; xlabel('Horizontal field of view (deg)');
ylabel('Angular error standard deviation (deg)'); title('Directional warning accuracy: FOV and angular error');
files(end+1)=saveFigure(f,figureDir,'directional_accuracy_fov_angle.png');

base=S.detailed(S.detailed.experiment=="baseline",:); f=figure('Visible','off','Color','w','Position',[100 100 1100 560]);
tiledlayout(1,2,'Padding','compact'); nexttile; bar(categorical(base.scenarioId),base.warningLeadTimeS); yline(1,'r--','1 s objective');
ylabel('Warning lead time (s)'); title('Principal scenario lead time'); grid on; xtickangle(45);
nexttile; bar(categorical(base.scenarioId),[base.missedWarning base.lateWarning],'stacked');
ylabel('Trial outcome indicator'); title('Missed and late warnings'); legend('Missed','Late'); grid on; xtickangle(45);
files(end+1)=saveFigure(f,figureDir,'principal_scenario_results.png');

cand=summary(summary.experiment=="candidate",:); f=newFigure(); hold on; grid on;
for i=1:height(cand)
    scatter(cand.falseAlarmsPerMinute(i),cand.timelyWarningFraction(i),70,cand.meanLeadTimeS(i),'filled');
    x=cand.falseAlarmsPerMinute(i); y=cand.timelyWarningFraction(i); label=cand.candidateName(i);
    if label=="Balanced" || label=="High performance"
        text(x-0.8,y+0.008,label,'HorizontalAlignment','right');
    elseif label=="Wide coverage"
        text(x+0.8,y-0.012,label,'HorizontalAlignment','left');
    else
        text(x+0.8,y,label,'HorizontalAlignment','left');
    end
end
colorbar; xlabel('False alarms per minute'); ylabel('Timely warning fraction'); ylim([0 1.05]);
title('Candidate specification trade-off (color = mean lead time)');
files(end+1)=saveFigure(f,figureDir,'candidate_pareto.png');
end

function f=newFigure()
f=figure('Visible','off','Color','w','Position',[100 100 760 520]);
end

function file=saveFigure(f,dir,name)
file=string(fullfile(dir,name)); exportgraphics(f,file,'Resolution',170); close(f);
end

function file=metricLine(summary,experiment,xlab,ylab,ttl,metric,dir,name)
s=summary(summary.experiment==experiment,:); [x,ord]=sort(s.parameterValue); y=s.(metric); y=y(ord);
f=newFigure(); plot(x,y,'o-','LineWidth',1.8,'MarkerFaceColor',[0.1 0.45 0.85]); grid on;
xlabel(xlab); ylabel(ylab); title(ttl); file=saveFigure(f,dir,name);
end

function viscirclesCompat(x,y,r)
th=linspace(0,2*pi,100); plot(x+r*cos(th),y+r*sin(th),'Color',[0.8 0.3 0.1],'LineStyle',':','LineWidth',1.5);
end
