function filtered=filterScan(scan,p)
% B2: three-point median only on locally comparable numerical returns.
% Preserve statuses, missing rays, edge rays; raw scan still guards motion.
filtered=scan; s=robot.sectorFeatures(scan,p); z=scan.z(:); n=numel(z);
l=[n; (1:n-1)']; r=[(2:n)';1]; st=scan.status(:);
mask=s.valid&s.valid(l)&s.valid(r)&st==1&st(l)==1&st(r)==1&abs(z(l)-z(r))<=p.dSeg;
filtered.z(mask)=median([z(l(mask)),z(mask),z(r(mask))],2);
end
