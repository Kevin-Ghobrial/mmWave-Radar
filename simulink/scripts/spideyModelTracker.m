function y = spideyModelTracker(u)
%SPIDEYMODELTRACKER Variant A alpha-beta or B-D constant-velocity Kalman.
persistent x P lastT initialized hits lastVariant
cfg=evalin('base','spideyModelConfig'); variant=cfg.phase2.variant;
if isempty(initialized)||u(1)<lastT||isempty(lastVariant)||variant~=lastVariant
    x=zeros(4,1); P=diag([1 1 9 9]); lastT=-inf; initialized=false; hits=0; lastVariant=variant;
end
y=reshape(u,1,[]); y(7)=0;
if u(7)<=0
    if initialized, y(2:3)=x(1:2); y(4:5)=x(3:4); y(7)=double(hits>=requiredHits(variant,cfg)); end
    return
end
z=reshape(u(2:3),2,1);
if ~initialized
    x(1:2)=z; initialized=true; hits=1;
else
    dt=max(u(1)-lastT,1e-3);
    if variant=="A"
        pred=x(1:2)+x(3:4)*dt; residual=z-pred;
        x(1:2)=pred+0.72*residual; x(3:4)=x(3:4)+(0.18/dt)*residual;
    else
        F=[1 0 dt 0;0 1 0 dt;0 0 1 0;0 0 0 1];
        G=[dt^2/2 0;0 dt^2/2;dt 0;0 dt]; Q=cfg.phase2.tracker.accelNoiseMps2^2*(G*G');
        xp=F*x; Pp=F*P*F'+Q; H=[1 0 0 0;0 1 0 0];
        noise=max(cfg.phase2.tracker.positionNoiseFloorM,cfg.radar.rangeStdM);
        R=eye(2)*noise^2; K=Pp*H'/(H*Pp*H'+R); x=xp+K*(z-H*xp); P=(eye(4)-K*H)*Pp;
    end
    hits=hits+1;
end
lastT=u(1); y(2:3)=x(1:2); y(4:5)=x(3:4); y(7)=double(hits>=requiredHits(variant,cfg));
end

function n=requiredHits(variant,cfg)
if variant=="A", n=2; else, n=cfg.phase2.tracker.confirmHits; end
end
