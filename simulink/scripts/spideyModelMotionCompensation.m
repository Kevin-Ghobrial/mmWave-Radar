function y = spideyModelMotionCompensation(u)
%SPIDEYMODELMOTIONCOMPENSATION Apply firmware-compatible yaw correction.
y=reshape(u,1,[]);
if u(7)>0
    y(4)=u(4)+u(6)*u(3);
    y(5)=u(5)-u(6)*u(2);
end
end
