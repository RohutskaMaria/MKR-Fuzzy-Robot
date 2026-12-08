function [ok,rel]=predictManeuver(scan,act,cmd,p,age,history)
% Approximate sampled swept disk check against adjacent-ray free wedges.
% Dynamic margin uses only configured upper speed bound, never world state.
% For each wedge test the maximum radius of disk intersection, using the
% ray nearest the disk center. Initial reserved disk is exempt, NOT proven free.
if nargin<5, age=0; end
if nargin<6, history=[]; end
ok=false; rel=false(1,p.nSectors); s=robot.sectorFeatures(scan,p);
z=scan.z(:); a=scan.angle(:); n=numel(a); da=2*pi/n;
assert(n>=3 && abs(a(1)+pi)<1e-8 && all(abs(diff(a)-da)<1e-8));
next=[2:n,1]'; valid=s.valid&s.valid(next); lim=min(z,z(next))*cos(da/2); lim(~valid)=0;
R0=p.bodyRadius+p.margin; q=[0 0 0]; vel=act;
if any(s.valid & scan.status(:)==1 & z<=R0), return; end
N=ceil(p.tauBrake/p.dtSim); M=round(p.dt/p.dtSim);
K=ceil(max(p.vMax/p.aBrake,p.wMax/p.aW)/p.dtSim)+2;
mid=a+da/2; wedgeSector=min(p.nSectors,1+floor((mid+pi)/(2*pi/p.nSectors)));
for j=1:N+M+K
    if j<=N, target=act; elseif j<=N+M, target=cmd; else, target=[0 0]; end
    dv=p.dtSim*[p.aV,p.aW]; if target(1)==0, dv(1)=p.dtSim*p.aBrake; end
    vel=vel+max(-dv,min(dv,target-vel));
    w=max(abs([vel(1)-p.L*vel(2)/2,vel(1)+p.L*vel(2)/2]));
    vel=vel*min(1,p.r*p.wheelMax/max(w,eps));
    q=robot.kinematics(q,vel,p.dtSim,p);
    R=R0+p.obstacleSpeedMax*(age+j*p.dtSim);
    d=hypot(q(1),q(2)); phi=atan2(q(2),q(1));
    % Angular distance from center direction to closest ray inside wedge.
    angleDiff=abs(mod(phi-mid+pi,2*pi)-pi); b=max(0,angleDiff-da/2);
    proj=d*cos(b); disc=R^2-(d*sin(b)).^2;
    outer=proj+sqrt(max(0,disc));
    use=disc>=0 & outer>R0+1e-12;
    if any(use)
        rel(unique(wedgeSector(use)))=true;
        % Valid current wedges always take precedence. A missing wedge may
        % use independent previous-scan geometric evidence, never a filled ray.
        if any(use & valid & outer>lim+1e-12), return; end
        missing=find(use & ~valid);
        for h=missing(:)'
            % Never override a restrictive current valid endpoint.
            ends=[h,next(h)]; known=ends(s.valid(ends));
            if any(outer(h)>z(known)*cos(da/2)+1e-12), return; end
            if isempty(history) || ~robot.historyWedgeCovered(history,mid(h),da,R0,outer(h),p)
                return;
            end
        end
    end
    % The prediction ends when the actual braking model has stopped.
    if j>=N+M && norm(vel)<1e-10, break; end
end
ok=true;
end
