function [cmd,cRel,reason] = selectStaticCommand(u,scan,s,act,p)
% Static pilot only. Front scalar clearance is a conservative proxy, not
% exact length of the free arc; sampled maneuver check is additional.
cmd=[0 0]; cRel=NaN; reason='no feasible candidate'; F=6:7;
if ~all(isfinite(s.distance(F))), reason='front unknown'; return; end
D=max(0,min(s.distance(F))-p.bodyRadius-p.margin);
for m=0:p.mMax
    trial=u*2^(-m);
    [ok,rel]=robot.staticManeuver(scan,act,trial,p);
    if ~ok, continue; end
    rel(F)=true;
    if ~all(isfinite(s.c(rel))), continue; end
    c=min(s.c(rel));
    if c<p.cMin, continue; end
    [ok,~]=robot.commandBounds(trial,act(1),c,D,p);
    if ok, cmd=trial; cRel=c; reason='candidate'; return; end
end
end
