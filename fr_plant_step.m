function x=fr_plant_step(x,cmd,goalStopped,sc,t)
% Discrete plant and independent evaluation. Same five substeps as v1.0.
% State: q(1:3), actual v/w, elapsed, min gap, path length, terminal code.
% Terminal: 0 running, 1 goal, 2 collision, 3 false_goal, 4 timeout.
x=x(:); if x(9)>0, return; end
p=sc.p; sub=p; sub.dt=p.dtSim; q=x(1:3)'; act=x(4:5)'; cmd=cmd(:)';
assert(all(isfinite(cmd)) && cmd(1)>=-1e-12 && cmd(1)<=p.vMax+1e-12 && abs(cmd(2))<=p.wMax+1e-12);
assert(max(abs([cmd(1)-p.L*cmd(2)/2,cmd(1)+p.L*cmd(2)/2]))<=p.r*p.wheelMax+1e-12);
for j=1:round(p.dt/p.dtSim)
    t0=t+(j-1)*p.dtSim; t1=t+j*p.dtSim; q0=q;
    [q,act]=robot.driveStep(q,act,cmd,sub);
    c0=robot.circlesAt(sc,t0); c1=robot.circlesAt(sc,t1);
    gap=robot.intervalClearance(q0,q,c0,c1,p);
    x(6)=t1; x(7)=min(x(7),gap); x(8)=x(8)+hypot(q(1)-q0(1),q(2)-q0(2));
    if gap<=0, x(9)=2; break; end
end
x(1:5)=[q(:);act(:)];
if x(9)==0 && goalStopped~=0 && norm(act)<1e-10
    if norm(q(1:2)-sc.goal)<=p.goalTol, x(9)=1; else, x(9)=3; end
end
if x(9)==0 && x(6)>=p.H-1e-9, x(9)=4; end
end
