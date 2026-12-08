function [supported,agree] = spatialSupport(scan,s,p)
% Appendix section 1, step 4. Uniform ordered, full-circle scan only.
z=scan.z(:); st=scan.status(:); n=numel(z); a=scan.angle(:);
assert(n>=3 && all(abs(diff(a)-2*pi/n)<1e-8) && abs(a(1)+pi)<1e-8, ...
    'Expected ordered full-circle scan, first angle -pi');
supported=false(n,1); agree=false(n,1);
for j=1:n
    l=mod(j-2,n)+1; r=mod(j,n)+1;
    if ~all(s.valid([l,j,r])), continue; end
    if all(st([l,j,r])==2)
        supported(j)=true; agree(j)=true;
    elseif all(st([l,j,r])==1) && abs(z(l)-z(r))<=p.dSeg
        supported(j)=true; agree(j)=abs(z(j)-(z(l)+z(r))/2)<=p.sigmaG;
    end
end
end
