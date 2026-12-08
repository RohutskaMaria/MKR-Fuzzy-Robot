function s = confidence(s,delta,freeSupport,gSupport,gAgree,p)
% (2.12)-(2.14). Input delta is already geometrically associated.
% delta=NaN for unsupported pairs; freeSupport=confirmed common clear.
% This module does NOT perform scan registration or decide visibility.
n=numel(s.idx); delta=delta(:); freeSupport=logical(freeSupport(:));
gSupport=logical(gSupport(:)); gAgree=logical(gAgree(:));
assert(all([numel(delta),numel(freeSupport),numel(gSupport),numel(gAgree)]==n));
assert(all(~gAgree|gSupport)&&all(~freeSupport|~isfinite(delta)));
s.Qt=nan(1,p.nSectors); s.Qg=s.Qt; s.c=s.Qt;
s.Mt=zeros(1,p.nSectors); s.Mg=s.Mt;
for k=1:p.nSectors
    mask=s.idx==k & s.valid; num=mask&isfinite(delta); free=mask&freeSupport;
    tM=nnz(free); tA=tM;
    if nnz(num)>=3
        vals=delta(num); tM=tM+numel(vals);
        tA=tA+nnz(abs(vals-median(vals))<=p.sigmaT);
    end
    gM=nnz(mask&gSupport); gA=nnz(mask&gSupport&gAgree);
    s.Mt(k)=tM; s.Mg(k)=gM; needed=p.hMin*s.count(k);
    if tM>0 && tM>=needed, s.Qt(k)=tA/tM; end
    if gM>0 && gM>=needed, s.Qg(k)=gA/gM; end
    if all(isfinite([s.eta(k),s.Qt(k),s.Qg(k)]))
        s.c(k)=s.eta(k)*min(s.Qt(k),s.Qg(k));
    end
end
end
