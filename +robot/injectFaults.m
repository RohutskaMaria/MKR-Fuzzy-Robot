function [obs,truth] = injectFaults(scan,f,p,stream)
% (2.10). scan.status: 0 unknown, 1 numeric hit, 2 confirmed clear.
% Explicitly confirmed clear beams are not treated as numeric hits.
% Draw every random vector on every call for reproducibility across modes.
z = scan.z(:); st = scan.status(:); N = numel(z);
assert(numel(st)==N && all(ismember(st,0:2)));
assert(f.sigma>=0 && f.pOut>=0 && f.pOut<=1 && f.pDrop>=0 && f.pDrop<=1);
% Optional precomputed numeric draws for Simulink; no RNG in its callbacks.
% The RandStream path retains the original order of all three draws.
if isstruct(stream)
    noise=stream.noise(:); out=logical(stream.out(:)); drop=logical(stream.drop(:));
    assert(numel(noise)==N && numel(out)==N && numel(drop)==N && all(isfinite(noise)), ...
        'Invalid precomputed sensor draws');
else
    noise = f.sigma*randn(stream,N,1); out = rand(stream,N,1)<f.pOut;
    drop = rand(stream,N,1)<f.pDrop;
end
num = st==1 & isfinite(z) & z>=0 & z<=p.rangeMax;
clear = st==2 & z==p.rangeMax;
st(~(num|clear))=0;
z(num)=min(p.rangeMax,max(p.rangeMin,z(num)+f.bias+noise(num)+f.outAmplitude*double(out(num))));
if isfield(f,'blockMask')
    assert(numel(f.blockMask)==N); drop=drop|logical(f.blockMask(:));
end
st(drop)=0; z(st==0)=NaN;
obs=scan; obs.z=z; obs.status=st;
truth=struct('numeric',num,'outlier',out&num,'dropout',drop & (num|clear), ...
    'noise',noise,'bias',f.bias); % NEVER pass truth to controller
end
