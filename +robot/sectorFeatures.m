function s = sectorFeatures(scan,p)
% (2.11). Full-circle 12-sector convention: [-pi,pi), 30 deg each.
a=mod(scan.angle(:)+pi,2*pi)-pi; z=scan.z(:); st=scan.status(:);
assert(numel(a)==numel(z)&&numel(st)==numel(z)&&all(isfinite(a)));
width=2*pi/p.nSectors; idx=min(p.nSectors,1+floor((a+pi)/width+1e-12));
valid=(st==1 & isfinite(z) & z>=p.rangeMin & z<=p.rangeMax) | (st==2 & z==p.rangeMax);
s.idx=idx; s.valid=valid; s.eta=zeros(1,p.nSectors); s.distance=nan(1,p.nSectors); s.count=zeros(1,p.nSectors);
for k=1:p.nSectors
    aidx=idx==k; s.count(k)=nnz(aidx);
    if s.count(k)==0, s.eta(k)=NaN; continue; end
    mask=aidx&valid; s.eta(k)=nnz(mask)/s.count(k);
    if any(mask), s.distance(k)=min(z(mask)); end
end
end
