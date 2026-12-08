function fr_slblock(block)
% Level-2 MATLAB S-function adapter. Normal simulation only.
% Controller and plant state are in DWork. Sensor draws are immutable and time-indexed.
setup(block);
end
function setup(b)
b.NumDialogPrms=2; b.DialogPrmsTunable={'Nontunable','Nontunable'};
role=b.DialogPrm(1).Data; cfg=b.DialogPrm(2).Data;
switch role
    case 'world', in=3; out=721; dt=cfg.p.dt;
    case 'sensor', in=721; out=721; dt=cfg.p.dt;
    case 'odometry', in=[3 2]; out=[3 2]; dt=cfg.dt;
    case 'controller', in=[721 3 2 2]; out=[2 1 6]; dt=cfg.dt;
    case 'plant', in=[2 1]; out=[3 2 4]; dt=cfg.p.dt;
    case 'evaluator', in=4; out=[1 4]; dt=cfg.dt;
    otherwise, error('Unknown block role');
end
b.NumInputPorts=numel(in); b.NumOutputPorts=numel(out);
for i=1:numel(in)
    b.InputPort(i).Dimensions=in(i); b.InputPort(i).DatatypeID=0;
    b.InputPort(i).Complexity='Real'; b.InputPort(i).DirectFeedthrough=~strcmp(role,'plant');
end
for i=1:numel(out)
    b.OutputPort(i).Dimensions=out(i); b.OutputPort(i).DatatypeID=0;
    b.OutputPort(i).Complexity='Real';
end
b.SampleTimes=[dt 0];
b.RegBlockMethod('Outputs',@outputs);
if any(strcmp(role,{'controller','plant'}))
    b.RegBlockMethod('PostPropagationSetup',@dwork);
    b.RegBlockMethod('InitializeConditions',@initialize);
    b.RegBlockMethod('Update',@update);
end
end
function dwork(b)
role=b.DialogPrm(1).Data; cfg=b.DialogPrm(2).Data;
switch role
    case 'controller', n=numel(pack(robot.initController()));
    case 'plant', n=9;
end
b.NumDworks=1; b.Dwork(1).Name='state'; b.Dwork(1).Dimensions=n;
b.Dwork(1).DatatypeID=0; b.Dwork(1).Complexity='Real'; b.Dwork(1).UsedAsDiscState=true;
end
function initialize(b)
role=b.DialogPrm(1).Data; cfg=b.DialogPrm(2).Data;
switch role
    case 'controller', x=pack(robot.initController());
    case 'plant'
        c=robot.circlesAt(cfg,0); q=cfg.q0;
        gap=robot.intervalClearance(q,q,c,c,cfg.p); assert(gap>0);
        x=[q(:);0;0;0;gap;0;0];
end
b.Dwork(1).Data=x;
end
function outputs(b)
role=b.DialogPrm(1).Data; cfg=b.DialogPrm(2).Data;
switch role
    case 'world'
        q=b.InputPort(1).Data(:)'; a=angles(); t=round(b.CurrentTime/cfg.p.dt)*cfg.p.dt;
        s=robot.raycastCircles(q,a,robot.circlesAt(cfg,t),cfg.p,t);
        b.OutputPort(1).Data=scanVector(s);
    case 'sensor'
        s=sensorStep(b); b.OutputPort(1).Data=scanVector(s);
    case 'odometry'
        % Ideal odometry fixture, same as MATLAB reference (not a measured pose).
        b.OutputPort(1).Data=b.InputPort(1).Data;
        b.OutputPort(2).Data=b.InputPort(2).Data;
    case 'controller'
        [u,m,d]=controlStep(b);
        b.OutputPort(1).Data=u(:); b.OutputPort(2).Data=double(m.goalStopped);
        b.OutputPort(3).Data=[d.cRel;d.alpha;d.threat;double(d.localRecovery);nnz(~isfinite(d.sectorC));reasonCode(d.reason)];
    case 'plant'
        x=b.Dwork(1).Data;
        b.OutputPort(1).Data=x(1:3); b.OutputPort(2).Data=x(4:5);
        b.OutputPort(3).Data=x(6:9);
    case 'evaluator'
        m=b.InputPort(1).Data(:); b.OutputPort(1).Data=double(m(4)>0);
        b.OutputPort(2).Data=m;
end
end
function update(b)
role=b.DialogPrm(1).Data; cfg=b.DialogPrm(2).Data;
switch role
    case 'controller', [~,m,~]=controlStep(b); x=pack(m);
    case 'plant'
        x=b.Dwork(1).Data;
        if x(9)>0 || b.CurrentTime>=cfg.p.H-1e-9, return; end
        x=fr_plant_step(x,b.InputPort(1).Data,b.InputPort(2).Data,cfg,round(b.CurrentTime/cfg.p.dt)*cfg.p.dt);
end
b.Dwork(1).Data=x;
end
function s=sensorStep(b)
% Pure function of input scan and sample index; repeated Outputs are identical.
cfg=b.DialogPrm(2).Data;
idx=round(b.CurrentTime/cfg.p.dt)+1;
assert(idx>=1 && idx<=size(cfg.draws.noise,2),'Sensor time outside fault schedule');
d=struct('noise',cfg.draws.noise(:,idx),'out',cfg.draws.out(:,idx), ...
    'drop',cfg.draws.drop(:,idx));
[s,~]=robot.injectFaults(vectorScan(b.InputPort(1).Data),cfg.fault,cfg.p,d);
end
function [u,m,d]=controlStep(b)
% FIS is immutable; no controller history is cached outside DWork.
persistent fis
if isempty(fis), fis=robot.buildFis(); end
m=unpack(b.Dwork(1).Data); p=b.DialogPrm(2).Data;
s=vectorScan(b.InputPort(1).Data);
[u,m,d]=robot.controllerStep(s,b.InputPort(2).Data,b.InputPort(3).Data, ...
    b.InputPort(4).Data,round(b.CurrentTime/p.dt)*p.dt,m,fis,p);
end
function a=angles()
a=-pi+(0:359)'*2*pi/360;
end
function x=scanVector(s)
x=[s.z(:);double(s.status(:));s.time];
end
function s=vectorScan(x)
x=x(:); s=struct('angle',angles(),'z',x(1:360),'status',x(361:720),'time',x(721));
end
function x=pack(m)
% Fixed layout; do not encode arbitrary MATLAB objects as doubles.
if isempty(m.prev), prev=zeros(721,1); pose=zeros(3,1); has=0;
else, prev=scanVector(m.prev); pose=m.prevPose(:); has=1; end
x=[has;prev;pose;m.turn;m.good;double(m.recovered);double(m.goalStopped); ...
    m.bestGoalDistance;m.stallCount;double(m.recoveryActive);m.recoveryEntry;m.recoverySide;m.recoveryClearCount];
end
function m=unpack(x)
x=x(:); m=robot.initController();
if x(1)>0, m.prev=vectorScan(x(2:722)); m.prevPose=x(723:725)'; end
m.turn=x(726); m.good=x(727); m.recovered=logical(x(728)); m.goalStopped=logical(x(729));
m.bestGoalDistance=x(730); m.stallCount=x(731); m.recoveryActive=logical(x(732));
m.recoveryEntry=x(733); m.recoverySide=x(734); m.recoveryClearCount=x(735);
end
function n=reasonCode(s)
labels={'invalid input','goal','stale or duplicate scan','waiting for scan history', ...
    'unknown','front unknown','no feasible candidate','waiting for recovery','candidate','turn recovery'};
n=find(strcmp(s,labels),1); if isempty(n), n=0; end
end
