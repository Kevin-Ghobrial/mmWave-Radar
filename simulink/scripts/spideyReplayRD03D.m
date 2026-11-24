function replay = spideyReplayRD03D(csvFile,outputFile)
%SPIDEYREPLAYRD03D Normalize and replay UART-derived target CSV measurements.
% Accepted columns (case-insensitive): timestamp_s or timestamp_ms; x_m or
% x_mm; y_m or y_mm; optional radial_velocity_mps/radial_velocity_cms and
% target_id. This consumes processed radar targets, not RF/IQ samples.
T=readtable(csvFile,'VariableNamingRule','preserve'); original=T.Properties.VariableNames;
canon=lower(regexprep(original,'[^a-zA-Z0-9]','_'));
t=column(T,canon,original,{'timestamp_s','time_s','timestamp'},1);
if any(strcmp(canon,'timestamp_ms'))||any(strcmp(canon,'time_ms'))
    t=column(T,canon,original,{'timestamp_ms','time_ms'},1)/1000;
end
x=column(T,canon,original,{'x_m','x'},NaN);
if any(strcmp(canon,'x_mm')), x=column(T,canon,original,{'x_mm'},NaN)/1000; end
y=column(T,canon,original,{'y_m','y'},NaN);
if any(strcmp(canon,'y_mm')), y=column(T,canon,original,{'y_mm'},NaN)/1000; end
rv=column(T,canon,original,{'radial_velocity_mps','radial_mps'},NaN);
if any(strcmp(canon,'radial_velocity_cms')), rv=column(T,canon,original,{'radial_velocity_cms'},NaN)/100; end
id=column(T,canon,original,{'target_id','track_id','slot'},1);
assert(all(isfinite(t))&&all(isfinite(x))&&all(isfinite(y)),'Required timestamp/X/Y values are missing or invalid.');

[~,order]=sortrows([t id],[1 2]); t=t(order); x=x(order); y=y(order); rv=rv(order); id=id(order);
vx=nan(size(x)); vy=nan(size(y)); risk=zeros(size(x)); direction=zeros(size(x)); tcpa=nan(size(x)); cpa=nan(size(x));
cfg=spideyDefaultConfig();
for target=unique(id(:))'
    rows=find(id==target); dt=diff(t(rows)); vx(rows(2:end))=diff(x(rows))./dt; vy(rows(2:end))=diff(y(rows))./dt;
end
for k=1:numel(t)
    p=[x(k) y(k)]; v=[vx(k) vy(k)]; r=norm(p); s2=dot(v,v);
    if all(isfinite(v))&&r>=0.05&&s2>=0.0025
        tcpa(k)=-dot(p,v)/s2; closing=-dot(p,v)/r;
        if tcpa(k)>0&&tcpa(k)<=cfg.collision.predictionHorizonS
            cpa(k)=norm(p+v*tcpa(k));
            if closing>=cfg.collision.minimumClosingSpeedMps
                if cpa(k)<=cfg.collision.criticalClearanceM&&tcpa(k)<=cfg.collision.criticalTtcS, risk(k)=3;
                elseif cpa(k)<=cfg.collision.bodyClearanceM&&tcpa(k)<=cfg.collision.highRiskTtcS, risk(k)=2;
                elseif cpa(k)<=cfg.collision.warningClearanceM, risk(k)=1; end
            end
        end
    end
    a=rad2deg(atan2(x(k),y(k))); aa=abs(a);
    if aa<45, direction(k)=1; elseif aa>=135, direction(k)=3; elseif a>=0, direction(k)=2; else, direction(k)=4; end
end
source=repmat("recorded_uart_target",numel(t),1);
replay=table(t,id,x,y,rv,vx,vy,tcpa,cpa,risk,direction,source, ...
    'VariableNames',{'timestamp_s','target_id','x_m','y_m','radial_velocity_mps', ...
    'estimated_vx_mps','estimated_vy_mps','tcpa_s','cpa_m','risk','direction','data_source'});
if nargin>=2&&strlength(string(outputFile))>0, writetable(replay,outputFile); end
end

function v=column(T,canon,original,candidates,default)
idx=[]; for k=1:numel(candidates), idx=find(strcmp(canon,candidates{k}),1); if ~isempty(idx), break; end, end
if isempty(idx), v=repmat(default,height(T),1); else, v=double(T.(original{idx})); end
end
