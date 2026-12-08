function [q,act] = driveStep(q,act,cmd,p)
% 2D acceleration-limited fixture; actual velocity separate from command.
% Simultaneous scalar ramp (wheel acceleration model not yet included).
N=round(p.dt/p.dtSim); assert(N>=1 && abs(N*p.dtSim-p.dt)<1e-10);
for j=1:N
    du=cmd-act; lim=p.dtSim*[p.aV,p.aW];
    if cmd(1)==0, lim(1)=p.dtSim*p.aBrake; end
    act=act+max(-lim,min(lim,du));
    % Uniform scaling preserves wheel speed bound.
    wheel=max(abs([act(1)-p.L*act(2)/2,act(1)+p.L*act(2)/2]));
    act=act*min(1,p.r*p.wheelMax/max(wheel,eps));
    q=robot.kinematics(q,act,p.dtSim,p);
end
end
