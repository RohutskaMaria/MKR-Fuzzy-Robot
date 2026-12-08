function [cmd,cRel,reason]=selectCommand(u,scan,s,act,p,age,turn,history)
% Common guard for all modes. Confidence gates only active channels.
if nargin<8, history=[]; end
cmd=[0 0]; cRel=NaN; reason='no feasible candidate'; F=6:7;
if ~all(isfinite(s.distance(F))&s.eta(F)>=p.hMin), reason='front unknown'; return; end
D=max(0,min(s.distance(F))-p.bodyRadius-p.margin);
% Scale mixed command first; optional local in-place turn if no scaled
% command is feasible. Same recovery candidate in every compared method.
candidates=(2.^(-(0:p.mMax)'))*u;
if abs(u(2))>1e-8 || D<p.dRef/2
    if abs(turn)~=1, turn=1; end
    if abs(u(2))>1e-8, turn=sign(u(2)); end
    candidates=[candidates;0,turn*min(.5,p.wMax)];
end
for i=1:size(candidates,1)
    trial=candidates(i,:);
    if p.constantSlow, trial(1)=min(trial(1),p.slowFactor*p.vMax); end
    [ok,rel]=robot.predictManeuver(scan,act,trial,p,age,history);
    if ~ok, continue; end
    rel(F)=true;
    cLim=NaN; if all(isfinite(s.c(rel))), cLim=min(s.c(rel)); end
    cArb=NaN; if all(isfinite(s.c(F))), cArb=min(s.c(F)); end
    if p.useConfidenceLimit && (~isfinite(cLim)||cLim<p.cMin), continue; end
    if p.useConfidenceArbitration && (~isfinite(cArb)||cArb<p.cMin), continue; end
    [ok,~]=robot.commandBounds(trial,act(1),cLim,D,p);
    if ~ok, continue; end
    % Recovery confidence is the minimum of ACTIVE channel requirements.
    cRel=cLim;
    if p.useConfidenceArbitration && p.useConfidenceLimit, cRel=min(cLim,cArb);
    elseif p.useConfidenceArbitration, cRel=cArb; end
    cmd=trial; reason='candidate';
    if i>p.mMax+1, reason='turn recovery'; end
    return;
end
end
