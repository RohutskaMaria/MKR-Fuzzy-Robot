function [ok,rel] = staticManeuver(scan,act,cmd,p)
% Pilot for STATIC circular-body 2D only. Estimated free wedges, sampled
% footprint; no ground truth or fault labels. Not a safety guarantee.
% Predict reaction (hold), command interval, and braking from current speed.
s=robot.sectorFeatures(scan,p); n=numel(scan.angle); da=2*pi/n;
assert(n>=3 && abs(scan.angle(1)+pi)<1e-8 && all(abs(diff(scan.angle)-da)<1e-8));
z=scan.z(:); next=[2:n,1]; next=next(:);
valid=s.valid & s.valid(next);
lim=min(z,z(next))*cos(da/2); lim(~valid)=0;
R=p.bodyRadius+p.margin; q=[0 0 0]; a=act; rel=false(1,p.nSectors); ok=false;
% Conservative footprint sample grid, spacing <= 0.025 m; additional
% half-diagonal inflation for sampling gaps. Exempt initial occupied disk.
h=.025; [X,Y]=meshgrid(-ceil(R/h)*h:h:ceil(R/h)*h);
keep=hypot(X,Y)<=R+h/sqrt(2); X=X(keep); Y=Y(keep);
% Boundary samples avoid missing very small translations at the grid edge.
phi0=(0:143)'*2*pi/144; X=[X;(R+h/sqrt(2))*cos(phi0)]; Y=[Y;(R+h/sqrt(2))*sin(phi0)];
% Check current observed hits within actual footprint + margin, even if
% the predicted motion does not add new occupied points.
if any(s.valid & scan.status(:)==1 & z<=R), return; end
N=ceil(p.tauBrake/p.dtSim); M=round(p.dt/p.dtSim);
K=ceil(max(p.vMax/p.aBrake,p.wMax/p.aW)/p.dtSim)+2;
for j=1:N+M+K
    if j<=N, target=act;
    elseif j<=N+M, target=cmd;
    else, target=[0 0]; end
    dv=p.dtSim*[p.aV,p.aW]; if target(1)==0, dv(1)=p.dtSim*p.aBrake; end
    a=a+max(-dv,min(dv,target-a));
    wheel=max(abs([a(1)-p.L*a(2)/2,a(1)+p.L*a(2)/2]));
    a=a*min(1,p.r*p.wheelMax/max(wheel,eps));
    q=robot.kinematics(q,a,p.dtSim,p);
    % Test new region only. For pure rotation of centered circular body,
    % footprint is unchanged; no fictitious newly occupied area.
    if hypot(q(1),q(2))<1e-12, continue; end
    xx=X+q(1); yy=Y+q(2); r=hypot(xx,yy);
    use=r>R+h/sqrt(2)+1e-12; if ~any(use), continue; end
    r=r(use); phi=mod(atan2(yy(use),xx(use))+pi,2*pi)-pi;
    ix=min(n,1+floor((phi+pi)/da));
    sector=min(p.nSectors,1+floor((phi+pi)/(2*pi/p.nSectors)));
    rel(unique(sector))=true;
    if any(~valid(ix) | r+h/sqrt(2)>lim(ix)), return; end
end
ok=true;
end
