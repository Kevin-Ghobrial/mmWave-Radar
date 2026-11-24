function files = spideyGeneratePhase2Figures(studyFile,figureDir)
%SPIDEYGENERATEPHASE2FIGURES Export Phase 2 comparison evidence.
if nargin<1, root=fileparts(fileparts(mfilename('fullpath'))); studyFile=fullfile(root,'results','phase2','phase2_study.mat'); end
if nargin<2, figureDir=fullfile(fileparts(studyFile),'figures'); end
if ~isfolder(figureDir), mkdir(figureDir); end
S=load(studyFile); V=S.variantSummary(S.variantSummary.split=="all",:); T=S.trials(S.trials.dataset=="main",:);
files=strings(0,1); labels={'Original','Tracking','Prediction','Optimized'}; colors=lines(4);

f=newFigure(); b=bar(1:4,V.falseWarningsPerMinute,'FaceColor','flat'); b.CData=colors; xticks(1:4); xticklabels(labels);
yline(5,'r--','5/min objective'); ylabel('False haptic events per minute'); title('False-warning rate by algorithm variant'); grid on;
files(end+1)=saveFigure(f,figureDir,'false_warning_variant_comparison.png');

f=newFigure(); b=bar(1:4,100*V.timelyWarningRate,'FaceColor','flat'); b.CData=colors; xticks(1:4); xticklabels(labels);
yline(95,'r--','95% objective'); ylim([0 105]); ylabel('Timely collision warnings (%)'); title('Timely warning rate'); grid on;
files(end+1)=saveFigure(f,figureDir,'timely_warning_variant_comparison.png');

f=newFigure(); hold on; grid on;
for i=1:4
    x=T.warningLeadTimeS(T.variant==string(char('A'+i-1))&T.isCollision); x=x(isfinite(x));
    jitter=0.13*sin((1:numel(x))*2.4); scatter(i+jitter,x,15,colors(i,:),'filled','MarkerFaceAlpha',.45);
    plot([i-.25 i+.25],[median(x) median(x)],'Color',colors(i,:),'LineWidth',3);
end
yline(1,'r--'); xlim([.5 4.5]); xticks(1:4); xticklabels(labels); ylabel('Warning lead time (s)');
title('Collision warning lead-time distributions (line = median)'); files(end+1)=saveFigure(f,figureDir,'warning_lead_distributions.png');

nonIds=unique(T.scenarioId(~T.isCollision),'stable'); A=zeros(numel(nonIds),1); D=A;
for i=1:numel(nonIds)
    A(i)=mean(T.falseWarningsPerMinute(T.variant=="A"&T.scenarioId==nonIds(i)));
    D(i)=mean(T.falseWarningsPerMinute(T.variant=="D"&T.scenarioId==nonIds(i)));
end
f=figure('Visible','off','Color','w','Position',[100 100 1150 590]); bar(categorical(nonIds),[A D]);
ylabel('False haptic events per minute'); title('False warnings by non-collision scenario'); legend('Original','Optimized'); grid on; xtickangle(40);
files(end+1)=saveFigure(f,figureDir,'false_warnings_by_scenario.png');

f=newFigure(); hold on; grid on;
for i=1:4
    x=T.trackingRmseM(T.variant==string(char('A'+i-1))); x=x(isfinite(x)); jitter=.13*cos((1:numel(x))*1.8);
    scatter(i+jitter,x,12,colors(i,:),'filled','MarkerFaceAlpha',.35); plot([i-.25 i+.25],[median(x) median(x)],'Color',colors(i,:),'LineWidth',3);
end
xlim([.5 4.5]); xticks(1:4); xticklabels(labels); ylabel('Tracking RMSE (m)'); title('Tracking error distributions');
files(end+1)=saveFigure(f,figureDir,'tracking_error_distributions.png');

ra=S.representative.A_walk_past; rd=S.representative.D_walk_past; rc=S.representative.D_high_closing_speed;
f=figure('Visible','off','Color','w','Position',[100 100 1050 640]); tiledlayout(2,1,'Padding','compact');
nexttile; stairs(ra.time,ra.predictor.risk,'Color',colors(1,:),'LineWidth',1.2); hold on;
stairs(rd.time,rd.predictor.risk,'Color',colors(3,:),'LineWidth',1.2); stairs(rd.time,rd.decision.risk,'Color',colors(4,:),'LineWidth',1.8);
grid on; ylabel('Risk class'); title('Non-collision close pass: raw predictor and optimized decision'); legend('Original predictor','Optimized predictor','Threat decision');
nexttile; stairs(rc.time,rc.predictor.risk,'Color',colors(3,:),'LineWidth',1.2); hold on; stairs(rc.time,rc.decision.risk,'Color',colors(4,:),'LineWidth',1.8);
grid on; xlabel('Time (s)'); ylabel('Risk class'); title('High-speed collision: predictor and confirmed decision'); legend('Predictor','Threat decision');
files(end+1)=saveFigure(f,figureDir,'risk_scores_representative_cases.png');

f=newFigure(); M=[rc.haptic.front rc.haptic.right rc.haptic.rear rc.haptic.left]; plot(rc.time,M,'LineWidth',1.3); grid on;
xlabel('Time (s)'); ylabel('Normalized motor command'); title('Optimized event-based haptic activation'); legend('Front','Right','Rear','Left');
files(end+1)=saveFigure(f,figureDir,'optimized_haptic_activations.png');

f=newFigure(); scatter(S.tuning.falseWarningsPerMinute,100*S.tuning.timelyWarningRate,60,S.tuning.meanLeadTimeS,'filled'); hold on;
scatter(V.falseWarningsPerMinute,100*V.timelyWarningRate,90,colors,'filled','MarkerEdgeColor','w');
for i=1:4
    yoff=0; if i==3, yoff=.45; elseif i==4, yoff=-.45; end
    text(V.falseWarningsPerMinute(i)+.4,100*V.timelyWarningRate(i)+yoff,labels{i});
end
xline(5,'r--'); yline(95,'r--'); grid on; xlabel('False haptic events/min'); ylabel('Timely warnings (%)');
title('Missed/late-warning versus false-warning trade-off'); colorbar;
files(end+1)=saveFigure(f,figureDir,'missed_false_tradeoff.png');

R=S.radarSummary; cfgNames=["High performance","Balanced","Noisy dropout"]; rmse=zeros(4,3); timely=zeros(4,3);
for i=1:4, for j=1:3
    q=R(R.variant==string(char('A'+i-1))&R.radarConfig==cfgNames(j),:); rmse(i,j)=q.trackingRmseM; timely(i,j)=100*q.timelyWarningRate;
end, end
f=newFigure(); bar(categorical(labels),rmse); ylabel('Tracking RMSE (m)'); title('Performance under measurement noise and dropouts');
legend(cfgNames,'Location','northwest'); grid on; files(end+1)=saveFigure(f,figureDir,'measurement_noise_performance.png');

f=newFigure(); bar(categorical(labels),timely); yline(95,'r--'); ylim([0 105]); ylabel('Timely warnings (%)');
title('Collision timing under radar degradation'); legend(cfgNames,'Location','southwest'); grid on;
files(end+1)=saveFigure(f,figureDir,'dropout_performance.png');

% Truth, measurements, tracker, and the path projected at first physical event.
f=newFigure(); hold on; grid on; axis equal; p=squeeze(rc.truth.localPositionM(:,1,:));
plot(p(:,1),p(:,2),'k-','LineWidth',2); z=reshape(rc.sensor.measurementPositionM,[],2); valid=all(isfinite(z),2);
scatter(z(valid,1),z(valid,2),10,[.6 .6 .6],'filled','MarkerFaceAlpha',.25);
j=find(any(rc.tracks.valid,1),1); e=squeeze(rc.tracks.positionM(:,j,:)); plot(e(:,1),e(:,2),'Color',colors(4,:),'LineWidth',1.5);
k=find(rc.haptic.event,1); jj=find(rc.tracks.id(k,:)==rc.decision.trackId(k),1);
if ~isempty(jj), ep=squeeze(rc.tracks.positionM(k,jj,:))'; ev=squeeze(rc.tracks.velocityMps(k,jj,:))'; tau=linspace(0,2,40)'; pred=ep+tau.*ev; plot(pred(:,1),pred(:,2),'r--','LineWidth',1.8); end
xlabel('Right, X (m)'); ylabel('Forward, Y (m)'); title('High-speed collision diagnostic trajectory');
legend('Ground truth','Radar measurements','Kalman track','Predicted trajectory','Location','best');
files(end+1)=saveFigure(f,figureDir,'trajectory_diagnostic.png');
end

function f=newFigure()
f=figure('Visible','off','Color','w','Position',[100 100 780 530]);
end

function file=saveFigure(f,dir,name)
file=string(fullfile(dir,name)); exportgraphics(f,file,'Resolution',170); close(f);
end
