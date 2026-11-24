function y = spideyModelCollision(u)
%SPIDEYMODELCOLLISION Variant-selectable CPA validation for model demo.
persistent consistent release lastT lastVariant
cfg=evalin('base','spideyModelConfig'); variant=cfg.phase2.variant;
if isempty(lastT)||u(1)<lastT||isempty(lastVariant)||variant~=lastVariant
    consistent=0; release=0; lastT=-inf; lastVariant=variant;
end
y=reshape(u,1,[]); y(8:9)=0; lastT=u(1); if u(7)<=0, return; end
p=reshape(u(2:3),1,[]); v=reshape(u(4:5),1,[]); r=norm(p); s2=dot(v,v);
if r<0.05||s2<0.0025, return; end
closing=-dot(p,v)/r; tcpa=-dot(p,v)/s2;
if variant=="A"||variant=="B", minClosing=cfg.collision.minimumClosingSpeedMps; warning=cfg.collision.warningClearanceM;
else, minClosing=cfg.phase2.predictor.minimumClosingSpeedMps; warning=cfg.phase2.predictor.warningClearanceM; end
risk=0;
if tcpa>0&&tcpa<=cfg.collision.predictionHorizonS&&closing>=minClosing
    cpa=norm(p+v*tcpa);
    if cpa<=cfg.collision.criticalClearanceM&&tcpa<=cfg.collision.criticalTtcS, risk=3;
    elseif cpa<=cfg.collision.bodyClearanceM&&tcpa<=cfg.collision.highRiskTtcS, risk=2;
    elseif cpa<=warning, risk=1; end
end
if variant=="C"||variant=="D"
    if risk>0, consistent=consistent+1; release=0; else, release=release+1; if release>=cfg.phase2.predictor.releaseFrames, consistent=0; end, end
    if consistent<cfg.phase2.predictor.consistencyFrames, risk=0; end
end
a=rad2deg(atan2(p(1),p(2))); aa=abs(a);
if aa<45, direction=1; elseif aa>=135, direction=3; elseif a>=0, direction=2; else, direction=4; end
y(8)=risk; y(9)=direction;
end
