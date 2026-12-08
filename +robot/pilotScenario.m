function sc = pilotScenario(name)
% Synthetic development scenes, not frozen experimental protocol.
p=robot.initialConfig(); p.H=60; p.obstacleSpeedMax=0; p.slowFactor=.6;
% Common, development-only local recovery parameters. Freeze after pilot.
p.enableRecovery=true; p.progressTol=.02; p.stallTime=3;
p.recoveryRange=.65; p.recoveryNear=.38; p.recoveryTarget=.30;
p.recoverySpeed=.10; p.recoveryGain=4; p.recoveryYawGain=2;
p.recoveryExitProgress=.03; p.recoveryExitScans=3; p.recoveryExitRange=.8;
p.recoveryCorridorPad=.04; p.recoveryClusterBand=.30; p.recoveryStillSpeed=.035;
sc=struct('name',char(name),'p',p,'q0',[0 0 0],'goal',[1.6 0], ...
    'circles',zeros(0,3),'velocity',zeros(0,2),'moveTime',zeros(0,1));
switch sc.name
    case 'empty'
    case 'offset', sc.circles=[.8 .25 .14];
    case 'blocking', sc.circles=[.8 0 .15];
    case 'crossing'
        sc.circles=[.8 -.65 .14]; sc.velocity=[0 .10]; sc.moveTime=14;
        sc.p.obstacleSpeedMax=.10;
    case 'approaching'
        sc.circles=[1.3 .22 .14]; sc.velocity=[-.08 0]; sc.moveTime=5;
        sc.p.obstacleSpeedMax=.08;
    otherwise, error('Unknown scene: %s',sc.name);
end
if isempty(sc.velocity), sc.velocity=zeros(size(sc.circles,1),2); sc.moveTime=zeros(size(sc.circles,1),1); end
assert(all(hypot(sc.velocity(:,1),sc.velocity(:,2))<=sc.p.obstacleSpeedMax+eps));
end
