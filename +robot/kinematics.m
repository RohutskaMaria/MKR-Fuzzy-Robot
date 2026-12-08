function [qNext, wheel] = kinematics(q,u,dt,p)
% (2.7), (2.8). Euler integration; row vectors [x y theta], [v omega].
assert(all(isfinite([q,u,dt])) && dt>0 && p.r>0 && p.L>0);
wheel = [(u(1)-p.L*u(2)/2)/p.r,(u(1)+p.L*u(2)/2)/p.r]; % left/right
qNext = q + dt*[u(1)*cos(q(3)),u(1)*sin(q(3)),u(2)];
qNext(3) = mod(qNext(3)+pi,2*pi)-pi;
end
