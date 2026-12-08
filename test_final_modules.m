function test_final_modules(fis)
if nargin<1, fis=robot.buildFis(); end
sc=robot.pilotScenario('crossing'); p=robot.configureMode(sc.p,'M11'); a=-pi+(0:359)'*2*pi/360; q=[0 0 0];
assert(norm(robot.circlesAt(sc,2)-[.8,-.45,.14])<1e-10);
assert(norm(robot.circlesAt(sc,100)-[.8,.75,.14])<1e-10);
scan=robot.raycastCircles(q,a,zeros(0,3),p,0);
[ok,rel]=robot.predictManeuver(scan,[0 0],[.1 0],p,0); assert(ok&&any(rel));
scan.status(:)=0; scan.z(:)=NaN; [ok,~]=robot.predictManeuver(scan,[0 0],[0 0],p,0); assert(~ok,'Dynamic unknown expansion');
empty=robot.pilotScenario('empty'); ps=robot.configureMode(empty.p,'M00');
scan=robot.raycastCircles(q,a,zeros(0,3),ps,0);
s=robot.sectorFeatures(scan,ps); s.c=nan(1,12);
[u,~,reason]=robot.selectCommand([.1 0],scan,s,[0 0],ps,0,1);
assert(strcmp(reason,'candidate')&&u(1)>.09,'Disabled confidence must not gate baseline');
ps=robot.configureMode(ps,'M01'); [u,~,~]=robot.selectCommand([.1 0],scan,s,[0 0],ps,0,1); assert(all(u==0));
ps=robot.configureMode(ps,'M11'); m=robot.initController();
[u,m,~]=robot.controllerStep(scan,q,[0 0],[1.6 0],0,m,fis,ps); assert(all(u==0));
[u,m,d]=robot.controllerStep(scan,q,[0 0],[1.6 0],.1,m,fis,ps); assert(all(u==0)&&strcmp(d.reason,'stale or duplicate scan'));
scan.time=.1; [u,m,~]=robot.controllerStep(scan,q,[0 0],[1.6 0],.1,m,fis,ps); assert(all(u==0));
scan.time=.2; [u,m,~]=robot.controllerStep(scan,q,[0 0],[1.6 0],.2,m,fis,ps); assert(u(1)>0);
scan.time=.3; [u,~,d]=robot.controllerStep(scan,q,[0 0],[1.6 0],.6,m,fis,ps); assert(all(u==0)&&strcmp(d.reason,'stale or duplicate scan'));
assert(robot.intervalClearance([0 0 0],[0 0 0],[-1 0 .1],[1 0 .1],ps)<0,'Crossing between samples');
% Filter removes isolated numeric spike but retains status; guard uses raw scan.
scan.z(:)=1; scan.status(:)=1; scan.z(180)=.2; fs=robot.filterScan(scan,ps); assert(fs.z(180)==1 && scan.z(180)==.2);
for mode={'B0','M00','B2','B3','M10','M01','M11'}
    pp=robot.configureMode(ps,mode{1}); assert(pp.useConfidenceArbitration==any(strcmp(mode{1},{'M10','M11'})));
    assert(pp.useConfidenceLimit==any(strcmp(mode{1},{'M01','M11'})));
end
% Local recovery activates on stalled observation, with bounded candidate.
sc=robot.pilotScenario('blocking'); pp=robot.configureMode(sc.p,'M11');
scan=robot.raycastCircles([.45 0 0],a,sc.circles,pp,0);
ss=robot.sectorFeatures(scan,pp); m=robot.initController(); m.bestGoalDistance=1;
m.stallCount=ceil(pp.stallTime/pp.dt); m.turn=1;
[ur,m]=robot.localRecovery([.1 0],scan,ss,[.45 0 0],sc.goal,[],[],m,pp);
assert(m.recoveryActive&&ur(1)>=0&&ur(1)<=pp.recoverySpeed&&abs(ur(2))<=pp.wMax);
pp.enableRecovery=false; [ur,m]=robot.localRecovery([.1 .2],scan,ss,[.45 0 0],sc.goal,[],[],m,pp);
assert(~m.recoveryActive&&isequal(ur,[.1 .2]));
fprintf('Final module assertions: PASS (engineering checks only)\n');
end
