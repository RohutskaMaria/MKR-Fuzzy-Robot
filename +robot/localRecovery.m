function [u,mem]=localRecovery(u,scan,s,qHat,g,oldScan,oldPose,mem,p)
% Shared engineering fallback for local stagnation / near stationary obstacle.
% Uses raw observed hits and odometry, never world geometry or fault labels.
% Ordinary motion remains the three-FIS command blend. Candidate recovery
% commands always pass the SAME physical and active-confidence guards.
if ~p.enableRecovery, mem.recoveryActive=false; return; end
[rho,e]=robot.goalGeometry(qHat,g);
if rho<mem.bestGoalDistance-p.progressTol
    mem.bestGoalDistance=rho; mem.stallCount=0;
else
    mem.stallCount=mem.stallCount+1;
end
h=find(s.valid & scan.status(:)==1);
if isempty(h)
    mem.recoveryActive=false; mem.bestGoalDistance=rho; mem.stallCount=0; return;
end
[near,i]=min(scan.z(h)); beta=scan.angle(h(i));
proj=scan.z(h).*cos(scan.angle(h)-e);
perp=abs(scan.z(h).*sin(scan.angle(h)-e));
R0=p.bodyRadius+p.margin;
blocked=any(proj>0 & proj<rho+R0 & perp<R0+p.recoveryCorridorPad);
% Apparent motion of the near return group in odometry coordinates.
% Not object tracking or proof that an obstacle is stationary. Used only
% to avoid proactive local recovery on clearly moving return groups.
still=p.obstacleSpeedMax==0;
if ~still && ~isempty(oldScan) && ~isempty(oldPose) && numel(h)>=3
    old=robot.sectorFeatures(oldScan,p); oh=find(old.valid&oldScan.status(:)==1);
    dt=scan.time-oldScan.time;
    if numel(oh)>=3 && dt>0 && dt<=p.ageMax
        a=nearCenter(scan,qHat,h,p); b=nearCenter(oldScan,oldPose,oh,p);
        if all(isfinite([a,b])), still=norm(a-b)/dt<p.recoveryStillSpeed; end
    end
end
if ~mem.recoveryActive && near<p.recoveryRange && ...
        (mem.stallCount>=ceil(p.stallTime/p.dt) || (near<p.recoveryNear && blocked && still))
    mem.recoveryActive=true; mem.recoveryEntry=rho; mem.recoveryClearCount=0;
    plus=abs(wrap(beta+pi/2-e)); minus=abs(wrap(beta-pi/2-e));
    if plus<minus-1e-8, mem.recoverySide=1;
    elseif minus<plus-1e-8, mem.recoverySide=-1;
    else, mem.recoverySide=mem.turn; end
    if abs(mem.recoverySide)~=1, mem.recoverySide=1; end
end
if ~mem.recoveryActive, return; end
if ~blocked && rho<mem.recoveryEntry-p.recoveryExitProgress
    mem.recoveryClearCount=mem.recoveryClearCount+1;
else, mem.recoveryClearCount=0; end
if mem.recoveryClearCount>=p.recoveryExitScans || near>p.recoveryExitRange
    mem.recoveryActive=false; mem.bestGoalDistance=rho; mem.stallCount=0; return;
end
% Tangent to the observed near return with radial distance correction.
radial=max(-1.5,min(1.5,p.recoveryGain*(near-p.recoveryTarget)));
angle=wrap(beta+atan2(mem.recoverySide,radial));
u=[p.recoverySpeed*max(0,cos(angle)),max(-p.wMax,min(p.wMax,p.recoveryYawGain*angle))];
end
function c=nearCenter(scan,q,h,p)
z=scan.z(h); h=h(z<=min(z)+p.recoveryClusterBand);
if numel(h)<3, c=[NaN NaN]; return; end
z=scan.z(h); a=scan.angle(h)+q(3);
c=q(1:2)+[mean(z.*cos(a)),mean(z.*sin(a))];
end
function a=wrap(a)
a=mod(a+pi,2*pi)-pi;
end
