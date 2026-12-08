function [delta,free,nu] = associateScans(scan,qHat,prev,prevPose,p)
% Pilot: full-circle uniform scans, centered LiDAR, estimated poses only.
% Match reprojected endpoints by angle; reject unsupported visibility edges.
% Clear overlap is a local angular proxy, not proof of shared free volume.
n=numel(scan.angle); delta=nan(n,1); free=false(n,1); nu=nan(1,p.nSectors);
if isempty(prev) || isempty(prevPose), return; end
h=scan.time-prev.time; da=2*pi/n;
if h<=0 || h>p.ageMax || numel(prev.angle)~=n, return; end
s=robot.sectorFeatures(scan,p); old=robot.sectorFeatures(prev,p);
z=prev.z(:); a=prev.angle(:)+prevPose(3);
X=prevPose(1)+z.*cos(a)-qHat(1); Y=prevPose(2)+z.*sin(a)-qHat(2);
r=hypot(X,Y); phi=mod(atan2(Y,X)-qHat(3)+pi,2*pi)-pi;
bin=mod(round((phi+pi)/da),n)+1;
[gs,~]=robot.spatialSupport(scan,s,p);
[oldgs,~]=robot.spatialSupport(prev,old,p);
% Only previously supported endpoints; current center is not filtered by agreement.
for j=1:n
    if ~s.valid(j) || ~gs(j), continue; end
    cand=find(old.valid & oldgs & bin==j & isfinite(r) & r>0);
    if isempty(cand), continue; end
    [~,ii]=min(r(cand)); b=cand(ii);
    if abs(mod(phi(b)-scan.angle(j)+pi,2*pi)-pi)>da/2+1e-10, continue; end
    l=mod(b-2,n)+1; rr=mod(b,n)+1;
    % Both transformed neighboring angles must bracket the current ray.
    pl=mod(phi(l)-scan.angle(j)+pi,2*pi)-pi;
    pr=mod(phi(rr)-scan.angle(j)+pi,2*pi)-pi;
    if ~(pl<=0 && pr>=0 && pr-pl<=4*da), continue; end
    if prev.status(b)==1 && scan.status(j)==1
        delta(j)=scan.z(j)-r(b);
    elseif prev.status(b)==2 && scan.status(j)==2
        free(j)=true;
    end
end
if abs(mod(qHat(3)-prevPose(3)+pi,2*pi)-pi)>2*pi/p.nSectors, return; end
% Relative change of sector minimum: not a tracked object's velocity.
for k=1:p.nSectors
    aidx=s.idx==k; supported=aidx & (isfinite(delta)|free);
    if nnz(supported)>=p.hMin*s.count(k) && s.eta(k)>=p.hMin && old.eta(k)>=p.hMin
        nu(k)=(old.distance(k)-s.distance(k))/h;
    end
end
end
