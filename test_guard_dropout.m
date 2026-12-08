function T=test_guard_dropout()
% Controlled diagnostic of existing guard, without relaxing it.
a=-pi+(0:359)'*2*pi/360; p=robot.pilotScenario('crossing'); p=p.p;
clean=robot.raycastCircles([0 0 0],a,zeros(0,3),p,0);
[ok,~]=robot.predictManeuver(clean,[0 0],[0 0],p,0); assert(ok);
indices=[1 91 181 271]'; dyn=false(size(indices)); stat=dyn;
for i=1:numel(indices)
    s=clean; s.status(indices(i))=0; s.z(indices(i))=NaN;
    dyn(i)=robot.predictManeuver(s,[0 0],[0 0],p,0);
    pp=p; pp.obstacleSpeedMax=0;
    stat(i)=robot.predictManeuver(s,[0 0],[0 0],pp,0);
end
T=table(indices,dyn,stat,'VariableNames',{'missingBeam','dynamicGuardAccepts','staticGuardAccepts'});
disp(T); assert(~any(dyn)&&all(stat),'Guard behavior differs from inspected code');
f=robot.faultProfile('mixed'); fprintf('P(no dropout in mixed scan)=%.6f (independent injected draws)\n',(1-f.pDrop)^360);
f=robot.faultProfile('dropout'); fprintf('P(no dropout in dropout scan)=%.6f\n',(1-f.pDrop)^360);
fprintf('Diagnostic reproduced; not a navigation or safety test.\n');
end
