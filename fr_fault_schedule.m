function draws=fr_fault_schedule(p,f,seed)
% Generate all sensor perturbations in ordinary MATLAB, before sim().
% Match runScenario: 360 rays, randn -> rand (outliers) -> rand (dropout).
% Extra column at H permits the final logged Outputs callback.
N=360; K=round(p.H/p.dt)+1;
assert(abs((K-1)*p.dt-p.H)<1e-10);
stream=RandStream('mt19937ar','Seed',seed);
draws=struct('noise',zeros(N,K),'out',false(N,K),'drop',false(N,K));
for k=1:K
    draws.noise(:,k)=f.sigma*randn(stream,N,1);
    draws.out(:,k)=rand(stream,N,1)<f.pOut;
    draws.drop(:,k)=rand(stream,N,1)<f.pDrop;
end
end
