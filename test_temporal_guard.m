function test_temporal_guard()
% Candidate regression fixtures, not full navigation tests.
sc=robot.pilotScenario('crossing'); p=sc.p; a=-pi+(0:359)'*2*pi/360;
old=robot.raycastCircles([0 0 0],a,zeros(0,3),p,0);
cur=old; cur.time=p.dt; cur.status(181)=0; cur.z(181)=NaN;
h=robot.guardHistory(old,[0 0 0],cur,[0 0 0],p);
assert(~robot.predictManeuver(cur,[0 0],[0 0],p,0));
assert(robot.predictManeuver(cur,[0 0],[0 0],p,0,h));
bad=old; bad.status(181)=0; bad.z(181)=NaN;
h=robot.guardHistory(bad,[0 0 0],cur,[0 0 0],p);
assert(~robot.predictManeuver(cur,[0 0],[0 0],p,0,h));
stale=cur; stale.time=1;
assert(isempty(robot.guardHistory(old,[0 0 0],stale,[0 0 0],p)));
h=robot.guardHistory(old,[0 0 0],cur,[0 0 0],p);
near=cur; near.status(182)=1; near.z(182)=p.bodyRadius+p.margin-.01;
assert(~robot.predictManeuver(near,[0 0],[0 0],p,0,h));
% Nonzero pose transform, full previous free scan.
h=robot.guardHistory(old,[0 0 0],cur,[.01 .005 .03],p);
assert(robot.predictManeuver(cur,[0 0],[0 0],p,0,h));
fprintf('TEMPORAL GUARD: PASS (engineering fixtures only)\n');
end
