function y = spideyModelHaptic(u)
%SPIDEYMODELHAPTIC Map risk to normalized virtual motor intensity.
y=reshape(u,1,[]); y(10)=0;
if u(8)==1, y(10)=90/255; elseif u(8)==2, y(10)=165/255; elseif u(8)>=3, y(10)=235/255; end
end
