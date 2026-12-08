function [u,detail] = behaviorCommands(qHat,g,s,nu,prevTurn,fis,p)
% (2.9),(2.15),(2.16). Intermediate candidate ONLY, not actuator command.
% s: sectorFeatures plus confidence. nu: signed approach per sector or NaN.
u=[0 0]; detail=struct('status','unknown','alpha',NaN,'turn',prevTurn,'threat',NaN,'ug',[0 0],'ua',[0 0]);
[rho,e]=robot.goalGeometry(qHat,g);
if rho<=p.goalTol, detail.status='goal'; return; end
F=6:7; L=8:9; R=4:5; % convention fixed at 12 sectors
assert(p.nSectors==12 && numel(nu)==12);
if ~all(isfinite(s.distance(F)) & s.eta(F)>=p.hMin), return; end
x=[min(1,rho/p.rhoRef),abs(e)/pi];
y=evalfis(fis.goal,x); ug=[p.vMax*y(1),p.wMax*sign(e)*y(2)];
if abs(e)>=pi/2, ug(1)=0; end
if e==0, ug(2)=0; end
geo=max(0,1-min(s.distance(F))/p.dRef); n=nu(F); n=n(isfinite(n));
chi=geo; if ~isempty(n), chi=max(geo,min(1,max(0,max(n))/p.nuRef)); end
left=groupDistance(s,L,p); right=groupDistance(s,R,p);
if ~isfinite(left)&&~isfinite(right), return; end
if ~isfinite(right), turn=1;
elseif ~isfinite(left), turn=-1;
elseif abs(left-right)>p.dHys, turn=sign(left-right);
elseif abs(prevTurn)==1, turn=prevTurn;
else, turn=sign(e); if turn==0, turn=1; end
end
if geo==0 && all(isfinite(nu(F))) && max(nu(F))<=0
    ua=ug;
else
    y=evalfis(fis.avoid,chi); ua=[p.vMax*y(1),p.wMax*turn*y(2)];
end
c=1;
if p.useConfidenceArbitration
    if ~all(isfinite(s.c(F))), return; end
    c=min(s.c(F));
end
alpha=robot.arbiterWeight(fis.arbMap,chi,c);
if ~all(isfinite([ug,ua,alpha])) || alpha<0 || alpha>1, return; end
u=(1-alpha)*ug+alpha*ua;
detail=struct('status','candidate','alpha',alpha,'turn',turn,'threat',chi,'ug',ug,'ua',ua);
end
function d=groupDistance(s,idx,p)
if all(isfinite(s.distance(idx)) & s.eta(idx)>=p.hMin), d=min(s.distance(idx)); else, d=NaN; end
end
