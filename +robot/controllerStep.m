function [cmd,mem,d]=controllerStep(scan,qHat,act,g,t,mem,fis,p)
% Environment-independent, single control cycle. No true pose, obstacles,
% fault labels, or simulator parameters except common design speed bound.
% Inputs: scan (angle,z,status,time), estimated pose/velocity, goal, time,
% previous controller state, FIS objects, controller configuration.
cmd=[0 0]; d=struct('reason','invalid input','cRel',NaN,'alpha',NaN, ...
    'threat',NaN,'sectorC',nan(1,p.nSectors),'nu',nan(1,p.nSectors), ...
    'localRecovery',false);
if mem.goalStopped, d.reason='goal'; return; end
if numel(qHat)~=3 || numel(act)~=2 || numel(g)~=2 || ~isscalar(t) || ...
        ~all(isfinite([qHat(:);act(:);g(:);t]))
    mem.good=0; mem.recovered=false; return;
end
qHat=qHat(:)'; act=act(:)'; g=g(:)';
if robot.goalGeometry(qHat,g)<=p.goalTol
    mem.goalStopped=true; d.reason='goal'; return;
end
if ~isstruct(scan)||~all(isfield(scan,{'angle','z','status','time'}))|| ...
        ~isscalar(scan.time)||~isfinite(scan.time)||numel(scan.z)~=360|| ...
        numel(scan.angle)~=360||numel(scan.status)~=360|| ...
        any(~isfinite(scan.angle(:)))||any(~ismember(scan.status(:),0:2))|| ...
        abs(scan.angle(1)+pi)>1e-8||any(abs(diff(scan.angle(:))-2*pi/360)>1e-8)
    mem.good=0; mem.recovered=false; return;
end
age=t-scan.time;
if age< -1e-10 || age>p.ageMax || (~isempty(mem.prev)&&scan.time<=mem.prev.time)
    d.reason='stale or duplicate scan'; mem.good=0; mem.recovered=false; return;
end
age=max(0,age);
% Standardize orientation for the fixed-length interface.
scan.angle=scan.angle(:); scan.z=scan.z(:); scan.status=scan.status(:);
s=robot.sectorFeatures(scan,p); [gs,ga]=robot.spatialSupport(scan,s,p);
[delta,free,nu]=robot.associateScans(scan,qHat,mem.prev,mem.prevPose,p);
s=robot.confidence(s,delta,free,gs,ga,p);
d.sectorC=s.c; d.nu=nu;
haveHistory=~isempty(mem.prev)&&scan.time-mem.prev.time<=p.ageMax;
oldScan=mem.prev; oldPose=mem.prevPose;
mem.prev=scan; mem.prevPose=qHat;
if ~haveHistory
    d.reason='waiting for scan history'; mem.good=0; mem.recovered=false; return;
end
b=s;
if p.filterBehavior
    fs=robot.filterScan(scan,p); b=robot.sectorFeatures(fs,p); b.c=s.c;
    % Keep the same raw-scan approach estimate and physical guard.
end
if p.thresholdController
    [u,v]=robot.thresholdCommands(qHat,g,b,nu,mem.turn,p);
else
    [u,v]=robot.behaviorCommands(qHat,g,b,nu,mem.turn,fis,p);
end
mem.turn=v.turn; d.alpha=v.alpha; d.threat=v.threat; d.reason=v.status;
if ~strcmp(v.status,'candidate') || ~all(isfinite(u))
    mem.good=0; mem.recovered=false; return;
end
% Local recovery is a COMMON exception to normal FIS command mixing.
% It never bypasses active confidence, freshness or physical guards.
[u,mem]=robot.localRecovery(u,scan,s,qHat,g,oldScan,oldPose,mem,p);
d.localRecovery=mem.recoveryActive;
history=robot.guardHistory(oldScan,oldPose,scan,qHat,p);
[trial,c,reason]=robot.selectCommand(u,scan,s,act,p,age,mem.turn,history); d.cRel=c;
if ~any(strcmp(reason,{'candidate','turn recovery'}))
    d.reason=reason; mem.good=0; mem.recovered=false; return;
end
active=p.useConfidenceArbitration||p.useConfidenceLimit;
if ~active || (isfinite(c)&&c>=p.cRec), mem.good=mem.good+1; else, mem.good=0; end
if active&&(~isfinite(c)||c<p.cMin), mem.recovered=false; end
if mem.good>=p.nRec, mem.recovered=true; end
if mem.recovered, cmd=trial; d.reason=reason; else, d.reason='waiting for recovery'; end
end
