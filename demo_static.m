function result = demo_static(scene,animate)
% Development fixture, not final experiments. Static circular obstacles only.
% scene: 'offset', 'blocking', 'empty'. A timeout is a legitimate outcome.
if nargin<1, scene='offset'; end
if nargin<2, animate=true; end
scene=char(scene); p=robot.initialConfig(); fis=robot.buildFis();
q=[0 0 0]; qHat=q; act=[0 0]; odoAct=act; g=[1.6 0];
switch scene
    case 'offset', circles=[.8 .25 .14];
    case 'blocking', circles=[.8 0 .15];
    case 'empty', circles=zeros(0,3);
    otherwise, error('Choose offset, blocking or empty');
end
p.H=60; n=360; angle=-pi+(0:n-1)'*2*pi/n;
fault=struct('sigma',0,'bias',0,'pOut',0,'outAmplitude',0,'pDrop',0);
stream=RandStream('mt19937ar','Seed',13);
N=round(p.H/p.dt); trajectory=nan(N+1,3); trajectory(1,:)=q;
% columns time, v, omega, actual v, actual omega, confidence, alpha, threat, clearance
log=nan(N,9); status=cell(N,1); prev=[]; prevPose=[]; turn=1;
recovered=false; good=0; collision=false; reached=false; terminal='timeout';
minClear=clearance(q,circles,p); goalStopped=false;
if animate, fig=figure('Name',['Static pilot: ',scene]); end
for k=1:N
    ideal=robot.raycastCircles(q,angle,circles,p,(k-1)*p.dt);
    [scan,~]=robot.injectFaults(ideal,fault,p,stream);
    s=robot.sectorFeatures(scan,p); [gs,ga]=robot.spatialSupport(scan,s,p);
    [delta,free,nu]=robot.associateScans(scan,qHat,prev,prevPose,p);
    s=robot.confidence(s,delta,free,gs,ga,p);
    [u,d]=robot.behaviorCommands(qHat,g,s,nu,turn,fis,p); turn=d.turn;
    c=NaN; cmd=[0 0]; reason=d.status;
    if strcmp(d.status,'goal'), goalStopped=true; end
    if strcmp(d.status,'candidate') && ~goalStopped
        [trial,c,reason]=robot.selectStaticCommand(u,scan,s,odoAct,p);
        if isfinite(c) && c>=p.cRec, good=good+1; else, good=0; end
        if ~isfinite(c) || c<p.cMin, recovered=false; end
        if good>=p.nRec, recovered=true; end
        if recovered && strcmp(reason,'candidate'), cmd=trial;
        elseif strcmp(reason,'candidate'), reason='waiting for recovery'; end
    else, recovered=false; good=0; end
    prev=scan; prevPose=qHat;
    % Independent simulator checks collisions at integration substeps.
    sub=p; sub.dt=p.dtSim;
    for j=1:round(p.dt/p.dtSim)
        [q,act]=robot.driveStep(q,act,cmd,sub);
        [qHat,odoAct]=robot.driveStep(qHat,odoAct,cmd,sub);
        gap=clearance(q,circles,p); minClear=min(minClear,gap);
        if gap<=0, collision=true; terminal='collision'; break; end
    end
    elapsed=(k-1)*p.dt+j*p.dtSim;
    trajectory(k+1,:)=q; log(k,:)=[scan.time,cmd,act,c,d.alpha,d.threat,minClear]; status{k}=reason;
    if ~collision && goalStopped && norm(act)<1e-10
        reached=norm(q(1:2)-g)<=p.goalTol;
        if reached, terminal='goal'; else, terminal='false_goal'; end
    end
    if animate && isgraphics(fig) && (mod(k,5)==1 || collision || reached)
        figure(fig); cla; drawScene(trajectory(1:k+1,:),g,circles,p,scan,prevPose); title(sprintf('%s | %.1f s | %s',scene,elapsed,reason),'Interpreter','none'); drawnow limitrate;
    end
    if collision || (goalStopped && norm(act)<1e-10), break; end
end
trajectory=trajectory(1:k+1,:); log=log(1:k,:); status=status(1:k);
result=struct('scene',scene,'goal',g,'circles',circles,'config',p,'fault',fault,'seed',13,'trajectory',trajectory,'log',log,'status',{status},'reached',reached,'collision',collision,'elapsed',elapsed,'terminal',terminal,'minClearance',minClear,'pathLength',sum(hypot(diff(trajectory(:,1)),diff(trajectory(:,2)))));
if ~isfolder('results'), mkdir('results'); end
save(fullfile('results',['static_',scene,'.mat']),'result');
T=array2table(log,'VariableNames',{'time','vCmd','omegaCmd','vAct','omegaAct','confidence','alpha','threat','minClearance'}); T.status=string(status); writetable(T,fullfile('results',['static_',scene,'.csv']));
fig2=figure('Name',['Static result: ',scene],'Visible',onOff(animate));
tiledlayout(2,2); nexttile; drawScene(trajectory,g,circles,p,[],[]); title(['Trajectory: ',terminal],'Interpreter','none');
nexttile; plot(log(:,1),log(:,2:3)); grid on; xlabel('t, s'); legend('v cmd, m/s','omega cmd, rad/s');
nexttile; plot(log(:,1),log(:,6:8)); grid on; ylim([0 1]); xlabel('t, s'); legend('confidence','alpha','threat');
nexttile; plot(log(:,1),log(:,4)); grid on; xlabel('t, s'); ylabel('Actual speed, m/s');
savefig(fig2,fullfile('results',['static_',scene,'.fig'])); exportgraphics(fig2,fullfile('results',['static_',scene,'.png']),'Resolution',200);
if ~animate, close(fig2); end
fprintf('Static pilot %s: terminal=%s reached=%d collision=%d elapsed=%.2f s minClearance=%.4f m path=%.4f m\n',scene,terminal,reached,collision,elapsed,minClear,result.pathLength);
end
function d=clearance(q,c,p)
if isempty(c), d=Inf; else, d=min(hypot(c(:,1)-q(1),c(:,2)-q(2))-c(:,3)-p.bodyRadius); end
end
function drawScene(tr,g,c,p,scan,pose)
plot(tr(:,1),tr(:,2),'b-','LineWidth',1.5); hold on; th=linspace(0,2*pi,100);
for i=1:size(c,1), fill(c(i,1)+c(i,3)*cos(th),c(i,2)+c(i,3)*sin(th),[.7 .7 .7],'EdgeColor','k'); end
plot(g(1),g(2),'rx','MarkerSize',10,'LineWidth',2); plot(tr(1,1),tr(1,2),'ko');
q=tr(end,:); plot(q(1)+p.bodyRadius*cos(th),q(2)+p.bodyRadius*sin(th),'b-','LineWidth',2); quiver(q(1),q(2),p.bodyRadius*cos(q(3)),p.bodyRadius*sin(q(3)),0,'b');
if ~isempty(scan), h=find(scan.status==1); plot(pose(1)+scan.z(h).*cos(scan.angle(h)+pose(3)),pose(2)+scan.z(h).*sin(scan.angle(h)+pose(3)),'.','Color',[.7 .2 .2]); end
axis equal; grid on; xlabel('x, m'); ylabel('y, m'); xlim([min(-.4,min(tr(:,1))-.3),max(2,max(tr(:,1))+.3)]); ylim([min(-1,min(tr(:,2))-.3),max(1,max(tr(:,2))+.3)]);
end
function a=onOff(x)
if x, a='on'; else, a='off'; end
end
