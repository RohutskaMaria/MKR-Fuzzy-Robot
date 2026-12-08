function [report,out,mdl]=run_simulink_check(scene,mode,fault,seed)
% Compare actual Simulink outputs with the MATLAB implementation, not Python.
if nargin<1, scene='empty'; end
if nargin<2, mode='M11'; end
if nargin<3, fault='clean'; end
if nargin<4, seed=13; end
[mdl,filename]=build_simulink_model(scene,mode,fault,seed);
sc=robot.pilotScenario(scene); ref=robot.runScenario(sc,mode,fault,seed,false,'');
out=sim(mdl);
Q=rows(out.get('slPose'),3); U=rows(out.get('slCommand'),2); V=rows(out.get('slVelocity'),2);
E=rows(out.get('slMetrics'),4); D=rows(out.get('slDiagnostics'),6);
% Stop block can log a final terminal sample. Compare commands only for
% executed intervals; terminal command at the last sample is not applied.
n=size(ref.log,1); nt=size(ref.trajectory,1);
assert(size(Q,1)>=nt && size(U,1)>=n && size(V,1)>=nt && size(E,1)>=nt,'Incomplete Simulink logs');
qerr=max(abs(Q(1:nt,:)-ref.trajectory),[],'all');
uerr=max(abs(U(1:n,:)-ref.log(:,2:3)),[],'all');
verr=max(abs(V(2:nt,:)-ref.log(:,4:5)),[],'all');
last=E(nt,:); codes={'running','goal','collision','false_goal','timeout'};
assert(last(4)>=0 && last(4)<=4 && last(4)==round(last(4)));
term=codes{last(4)+1}; terr=abs(last(1)-ref.elapsed); perr=abs(last(3)-ref.pathLength);
if isinf(last(2))&&isinf(ref.minClearance), gerr=0; else, gerr=abs(last(2)-ref.minClearance); end
pass=strcmp(term,ref.terminal)&&all([qerr,uerr,verr,terr,perr,gerr]<=1e-6)&&size(Q,1)==nt;
report=table(string(scene),string(mode),string(fault),seed,string(ref.terminal),string(term), ...
    qerr,uerr,verr,terr,gerr,perr,pass,'VariableNames',{'scene','mode','fault','seed','matlabTerminal','simulinkTerminal','maxPoseError','maxCommandError','maxVelocityError','elapsedError','clearanceError','pathError','parityPass'});
folder=robot.newResultDir('simulink'); writetable(report,fullfile(folder,'parity.csv'));
save(fullfile(folder,'simulation.mat'),'report','out','ref','filename','Q','U','V','E','D');
f=figure('Name','MATLAB / Simulink parity'); tiledlayout(1,2);
nexttile; plot(ref.trajectory(:,1),ref.trajectory(:,2),'b-','LineWidth',1.5); hold on;
plot(Q(:,1),Q(:,2),'r--'); plot(sc.goal(1),sc.goal(2),'kx'); axis equal; grid on; legend('MATLAB','Simulink','Goal'); xlabel('x, m'); ylabel('y, m');
nexttile; cmdLog=out.get('slCommand'); plot(cmdLog.Time,U); grid on; xlabel('t, s'); legend('v, m/s','omega, rad/s');
savefig(f,fullfile(folder,'parity.fig')); exportgraphics(f,fullfile(folder,'parity.png'),'Resolution',200);
disp(report); if pass, fprintf('SIMULINK PARITY: PASS\n'); else, fprintf('SIMULINK PARITY: REVIEW\n'); end
fprintf('Results: %s\n',folder);
end
function x=rows(ts,n)
assert(isa(ts,'timeseries'),'Expected timeseries logs');
x=ts.Data;
if ~ts.IsTimeFirst, x=permute(x,[ndims(x),1:ndims(x)-1]); end
x=reshape(x,numel(ts.Time),[]); assert(size(x,2)==n,'Unexpected signal dimension');
end
