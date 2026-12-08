function run_smoke_tests()
% Unit tests and empty-scene fixture; no final experiments.
p=robot.initialConfig(); f=robot.buildFis();
[q,w]=robot.kinematics([0 0 0],[.1 0],.1,p);
assert(norm(q-[.01 0 0])<1e-12 && abs(w(1)-w(2))<1e-12);
[q,~]=robot.kinematics([0 0 0],[0 1],.1,p); assert(norm(q-[0 0 .1])<1e-12);
a0=robot.raycastCircles([0 0 0],[-pi;0;pi/2],[1 0 .2],p,0);
assert(a0.status(2)==1 && abs(a0.z(2)-.8)<1e-12 && all(a0.status([1 3])==2));
a1=robot.raycastCircles([0 0 0],0,[.9 0 .2],p,.1); assert(abs(a1.z-.7)<1e-12);
n=360; scan=struct('angle',-pi+(0:n-1)'*2*pi/n,'z',ones(n,1),'status',ones(n,1),'time',0);
s=robot.sectorFeatures(scan,p); assert(all(s.count==30)&&all(s.eta==1));
[gs,ga]=robot.spatialSupport(scan,s,p);
s=robot.confidence(s,zeros(n,1),false(n,1),gs,ga,p); assert(all(s.c==1));
% No temporal support -> unknown, not 0 or 1.
s=robot.confidence(s,nan(n,1),false(n,1),gs,ga,p); assert(all(isnan(s.c)));
% One isolated numeric outlier is retained in minimum and reduces score.
scan.z(165)=.2; s=robot.sectorFeatures(scan,p); [gs,ga]=robot.spatialSupport(scan,s,p);
delta=zeros(n,1); delta(165)=-.8;
s=robot.confidence(s,delta,false(n,1),gs,ga,p);
assert(s.distance(s.idx(165))==.2 && s.c(s.idx(165))<1);
% All invalid: no sector clearance.
scan.status(:)=0; s=robot.sectorFeatures(scan,p); assert(all(s.eta==0)&&all(isnan(s.distance)));
[u,d]=robot.behaviorCommands([0 0 0],[1 0],s,nan(1,12),0,f,p); assert(all(u==0)&&strcmp(d.status,'unknown'));
% Fault stream reproducibility and explicit missing status.
scan.z(:)=1; scan.status(:)=1;
fault=struct('sigma',.02,'bias',.01,'pOut',.05,'outAmplitude',.4,'pDrop',.1);
[a,~]=robot.injectFaults(scan,fault,p,RandStream('mt19937ar','Seed',13));
[b,~]=robot.injectFaults(scan,fault,p,RandStream('mt19937ar','Seed',13));
assert(isequaln(a,b)); fault.pDrop=1;
[a,~]=robot.injectFaults(scan,fault,p,RandStream('mt19937ar','Seed',13)); assert(all(a.status==0)&&all(isnan(a.z)));
[ok,~]=robot.commandBounds([.12 0],0,.6,1,p); assert(ok);
[ok,~]=robot.commandBounds([.13 0],0,.6,1,p); assert(~ok);
[ok,~]=robot.commandBounds([.1 0],.2,1,.04,p); assert(~ok);
[ok,~]=robot.commandBounds([.1 0],0,NaN,1,p); assert(~ok);
p.useConfidenceLimit=false; [ok,~]=robot.commandBounds([.1 0],0,NaN,1,p); assert(ok);
% The raw FIS remains available for inspection. Check actual lookup output.
check_arbiter(f.arbMap);
res=demo_free_space(false); assert(res.reached,'Empty-scene fixture failed');
fprintf('Smoke assertions passed; not evidence of navigation robustness.\n');
end
