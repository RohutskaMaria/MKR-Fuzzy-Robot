function result=runScenario(sc,mode,faultName,seed,animate,saveDir,fis)
% Closed-loop 2D pilot. World/evaluator isolated from controllerStep.
if nargin<5, animate=false; end
if nargin<6, saveDir=''; end
if nargin<7, fis=robot.buildFis(); end
p=robot.configureMode(sc.p,mode); f=robot.faultProfile(faultName);
stream=RandStream('mt19937ar','Seed',seed); q=sc.q0; qHat=q;
act=[0 0]; odoAct=act; g=sc.goal; mem=robot.initController();
a=-pi+(0:359)'*2*pi/360; N=round(p.H/p.dt); M=round(p.dt/p.dtSim);
assert(abs(N*p.dt-p.H)<1e-10 && abs(M*p.dtSim-p.dt)<1e-10);
trajectory=nan(N+1,3); trajectory(1,:)=q; times=nan(N+1,1); times(1)=0;
% time, cmd v/w, actual v/w, cRel, alpha, threat, minimum clearance,
% unknown sector count, mean finite sector confidence, number injected hits/dropouts
log=nan(N,14); sectorC=nan(N,p.nSectors); approach=sectorC; status=cell(N,1);
c=robot.circlesAt(sc,0); minClear=robot.intervalClearance(q,q,c,c,p);
assert(minClear>0,'Initial overlap in development scene');
reached=false; collision=false; terminal='timeout'; elapsed=0; pathLength=0;
if animate, fig=figure('Name',['2D pilot: ',sc.name,' ',mode]); end
sub=p; sub.dt=p.dtSim;
for k=1:N
    t=(k-1)*p.dt; c=robot.circlesAt(sc,t);
    ideal=robot.raycastCircles(q,a,c,p,t);
    [scan,labels]=robot.injectFaults(ideal,f,p,stream);
    obsPose=qHat;
    [cmd,mem,d]=robot.controllerStep(scan,qHat,odoAct,g,t,mem,fis,p);
    assert(all(isfinite(cmd)) && cmd(1)>=-1e-12 && cmd(1)<=p.vMax+1e-12 && abs(cmd(2))<=p.wMax+1e-12);
    assert(max(abs([cmd(1)-p.L*cmd(2)/2,cmd(1)+p.L*cmd(2)/2]))<=p.r*p.wheelMax+1e-12);
    for j=1:M
        t0=t+(j-1)*p.dtSim; t1=t+j*p.dtSim;
        q0=q; [q,act]=robot.driveStep(q,act,cmd,sub);
        [qHat,odoAct]=robot.driveStep(qHat,odoAct,cmd,sub); % ideal odometry fixture
        c0=robot.circlesAt(sc,t0); c1=robot.circlesAt(sc,t1);
        gap=robot.intervalClearance(q0,q,c0,c1,p); minClear=min(minClear,gap);
        pathLength=pathLength+hypot(q(1)-q0(1),q(2)-q0(2)); elapsed=t1;
        if gap<=0, collision=true; terminal='collision'; break; end
    end
    trajectory(k+1,:)=q; times(k+1)=elapsed; sectorC(k,:)=d.sectorC; approach(k,:)=d.nu;
    known=d.sectorC(isfinite(d.sectorC)); avg=NaN; if ~isempty(known), avg=mean(known); end
    log(k,:)=[t,cmd,act,d.cRel,d.alpha,d.threat,minClear,nnz(~isfinite(d.sectorC)),avg,nnz(labels.outlier),nnz(labels.dropout),double(d.localRecovery)];
    status{k}=d.reason;
    if ~collision && mem.goalStopped && norm(act)<1e-10
        reached=norm(q(1:2)-g)<=p.goalTol;
        if reached, terminal='goal'; else, terminal='false_goal'; end
    end
    if animate && isgraphics(fig) && (mod(k,5)==1||collision||reached)
        figure(fig); cla; drawScene(trajectory(1:k+1,:),g,robot.circlesAt(sc,elapsed),p,scan,obsPose,sc);
        title(sprintf('%s / %s | %.1f s | %s',sc.name,mode,elapsed,d.reason),'Interpreter','none'); drawnow limitrate;
    end
    if collision || (mem.goalStopped&&norm(act)<1e-10), break; end
end
trajectory=trajectory(1:k+1,:); times=times(1:k+1); log=log(1:k,:); status=status(1:k);
sectorC=sectorC(1:k,:); approach=approach(1:k,:);
result=struct('scene',sc.name,'mode',mode,'faultName',faultName,'goal',g, ...
    'scenario',sc,'config',p,'fault',f,'seed',seed,'trajectory',trajectory, ...
    'times',times,'log',log,'sectorConfidence',sectorC,'approach',approach,'status',{status}, ...
    'reached',reached,'collision',collision,'elapsed',elapsed,'terminal',terminal, ...
    'minClearance',minClear,'pathLength',pathLength,'timeForMetric',p.H, ...
    'recoveryCycles',nnz(log(:,14))); 
if reached, result.timeForMetric=elapsed; end
fprintf('%s | %s | %s | seed=%d | %s | t=%.2f | gap=%.4f | path=%.4f\n',sc.name,mode,faultName,seed,terminal,elapsed,minClear,pathLength);
if ~isempty(saveDir)
    if ~isfolder(saveDir), mkdir(saveDir); end
    stem=fullfile(saveDir,sprintf('%s_%s_%s_seed%d',sc.name,mode,faultName,seed));
    save([stem,'.mat'],'result');
    T=array2table(log,'VariableNames',{'time','vCmd','omegaCmd','vAct','omegaAct','confidence','alpha','threat','minClearance','unknownSectors','meanSectorConfidence','injectedOutliers','injectedDropouts','localRecovery'});
    T.status=string(status); writetable(T,[stem,'.csv']);
    % Plot actual output only; never substitute a reference trajectory.
    fig2=figure('Name',['Result: ',sc.name,' ',mode],'Visible','off');
    tiledlayout(2,2); nexttile; drawScene(trajectory,g,robot.circlesAt(sc,elapsed),p,[],[],sc); title(['Trajectory: ',terminal],'Interpreter','none');
    nexttile; plot(log(:,1),log(:,2:3)); grid on; xlabel('t, s'); legend('v cmd, m/s','omega cmd, rad/s');
    nexttile; plot(log(:,1),log(:,6:8)); grid on; ylim([0 1]); xlabel('t, s'); legend('confidence','alpha','threat');
    nexttile; plot(log(:,1),log(:,4)); grid on; xlabel('t, s'); ylabel('Actual speed, m/s');
    savefig(fig2,[stem,'.fig']); exportgraphics(fig2,[stem,'.png'],'Resolution',200);
    if animate, set(fig2,'Visible','on'); else, close(fig2); end
end
end
function drawScene(tr,g,c,p,scan,pose,sc)
plot(tr(:,1),tr(:,2),'b-','LineWidth',1.5); hold on; th=linspace(0,2*pi,100);
for i=1:size(c,1)
    if any(sc.velocity(i,:)~=0)
        endC=sc.circles(i,1:2)+sc.velocity(i,:)*sc.moveTime(i);
        plot([sc.circles(i,1),endC(1)],[sc.circles(i,2),endC(2)],'k:');
        plot(sc.circles(i,1),sc.circles(i,2),'k+');
    end
    fill(c(i,1)+c(i,3)*cos(th),c(i,2)+c(i,3)*sin(th),[.7 .7 .7],'EdgeColor','k');
end
plot(g(1),g(2),'rx','MarkerSize',10,'LineWidth',2); plot(tr(1,1),tr(1,2),'ko');
q=tr(end,:); plot(q(1)+p.bodyRadius*cos(th),q(2)+p.bodyRadius*sin(th),'b-','LineWidth',2);
quiver(q(1),q(2),p.bodyRadius*cos(q(3)),p.bodyRadius*sin(q(3)),0,'b');
if ~isempty(scan), h=find(scan.status==1); plot(pose(1)+scan.z(h).*cos(scan.angle(h)+pose(3)),pose(2)+scan.z(h).*sin(scan.angle(h)+pose(3)),'.','Color',[.7 .2 .2]); end
axis equal; grid on; xlabel('x, m'); ylabel('y, m'); xlim([min(-.4,min(tr(:,1))-.3),max(2,max(tr(:,1))+.3)]); ylim([min(-1,min(tr(:,2))-.3),max(1,max(tr(:,2))+.3)]);
end
