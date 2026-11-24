function y = spideyModelSensor(u)
%SPIDEYMODELSENSOR Deterministic range/bearing sensor for the Simulink demo.
% Full stochastic and multi-target experiments are implemented by
% spideyRunScenario; this stage gives the saved model an executable signal path.
persistent lastSample
if isempty(lastSample) || u(1) < lastSample, lastSample = -inf; end
cfg = evalin('base','spideyModelConfig');
y = reshape(u,1,[]); y(7)=0;
if u(1)-lastSample+1e-9 < 1/cfg.radar.updateRateHz, return; end
lastSample=u(1); r=hypot(u(2),u(3)); b=atan2(u(2),u(3));
if r<cfg.radar.minRangeM || r>cfg.radar.maxRangeM || ...
        abs(rad2deg(b))>cfg.radar.horizontalFovDeg/2
    return
end
% Repeatable deterministic perturbations keep model runs reproducible.
rn=cfg.radar.rangeStdM*sin(17.3*u(1)+0.4);
bn=deg2rad(cfg.radar.angleStdDeg)*sin(11.7*u(1)+1.2);
rm=max(cfg.radar.minRangeM,r+rn); bm=b+bn;
y(2)=rm*sin(bm); y(3)=rm*cos(bm); y(7)=1;
end
