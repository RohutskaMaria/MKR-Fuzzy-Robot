function test_static_modules()
p=robot.initialConfig(); a=-pi+(0:359)'*2*pi/360;
q=[0 0 0]; empty=zeros(0,3); old=robot.raycastCircles(q,a,empty,p,0);
new=robot.raycastCircles(q,a,empty,p,p.dt);
[delta,free,nu]=robot.associateScans(new,q,old,q,p);
assert(all(isnan(delta)) && all(free) && all(nu==0),'Identical clear scans');
[delta,free,nu]=robot.associateScans(old,q,old,q,p);
assert(all(isnan(delta)) && ~any(free) && all(isnan(nu)),'Duplicate scan');
old=robot.raycastCircles(q,a,[.8 0 .15],p,0); q2=[.02 0 0]; new=robot.raycastCircles(q2,a,[.8 0 .15],p,p.dt);
[delta,~,~]=robot.associateScans(new,q2,old,q,p); assert(isfinite(delta(181)) && abs(delta(181))<1e-10,'Ego compensation center ray');
scan=robot.raycastCircles(q,a,empty,p,0); [ok,~]=robot.staticManeuver(scan,[0 0],[.1 0],p); assert(ok,'Clear maneuver');
scan.status(:)=0; scan.z(:)=NaN; [ok,~]=robot.staticManeuver(scan,[.2 0],[.2 0],p); assert(~ok,'Unknown moving space');
[ok,~]=robot.staticManeuver(scan,[0 0],[.001 0],p); assert(~ok,'Small translation into unknown');
scan=robot.raycastCircles(q,a,[.29 0 .1],p,0); [ok,~]=robot.staticManeuver(scan,[.2 0],[.2 0],p); assert(~ok,'Near obstacle');
fprintf('Static module assertions: PASS (engineering checks only)\n');
end
