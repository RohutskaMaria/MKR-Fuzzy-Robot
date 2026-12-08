function [u,d]=thresholdCommands(qHat,g,s,nu,turn,p)
% B0: simple reactive threshold baseline, not an optimized algorithm.
u=[0 0]; d=struct('status','unknown','alpha',NaN,'turn',turn,'threat',NaN,'ug',[0 0],'ua',[0 0]);
[rho,e]=robot.goalGeometry(qHat,g); F=6:7; L=8:9; R=4:5;
if rho<=p.goalTol, d.status='goal'; return; end
if ~all(isfinite(s.distance(F))&s.eta(F)>=p.hMin), return; end
geo=max(0,1-min(s.distance(F))/p.dRef); n=nu(F); n=n(isfinite(n));
chi=geo; if ~isempty(n), chi=max(chi,min(1,max(0,max(n))/p.nuRef)); end
left=min(s.distance(L)); right=min(s.distance(R));
if ~all(isfinite(s.distance(L))&s.eta(L)>=p.hMin), left=NaN; end
if ~all(isfinite(s.distance(R))&s.eta(R)>=p.hMin), right=NaN; end
if ~isfinite(left)&&~isfinite(right), return; end
if ~isfinite(right), turn=1; elseif ~isfinite(left), turn=-1;
elseif abs(left-right)>p.dHys, turn=sign(left-right); end
if abs(turn)~=1, turn=1; end
ug=[p.vMax*min(1,rho/p.rhoRef)*max(0,cos(e)),max(-p.wMax,min(p.wMax,2*e))];
ua=[0,turn*.6*p.wMax];
if chi>=.45, u=ua; else, u=ug; end
d=struct('status','candidate','alpha',double(chi>=.45),'turn',turn,'threat',chi,'ug',ug,'ua',ua);
end
