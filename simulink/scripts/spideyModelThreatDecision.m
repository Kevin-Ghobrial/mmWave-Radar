function y = spideyModelThreatDecision(u)
%SPIDEYMODELTHREATDECISION Variant-selectable confirmation and hysteresis.
persistent active confirm release heldRisk heldDirection lastT
if isempty(lastT)||u(1)<lastT
    active=false; confirm=0; release=0; heldRisk=0; heldDirection=0; lastT=-inf;
end
cfg=evalin('base','spideyModelConfig'); y=reshape(u,1,[]); lastT=u(1);
if cfg.phase2.variant~="D", return; end
if u(8)>0
    confirm=confirm+1; release=0;
    if ~active&&confirm>=cfg.phase2.decision.confirmFrames, active=true; heldRisk=u(8); heldDirection=u(9); end
    if active, heldRisk=max(heldRisk,u(8)); if u(9)==heldDirection, heldDirection=u(9); end, end
else
    confirm=0; release=release+1;
    if release>=cfg.phase2.decision.releaseFrames, active=false; heldRisk=0; heldDirection=0; end
end
y(8)=heldRisk*double(active); y(9)=heldDirection*double(active);
end
