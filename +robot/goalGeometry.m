function [rho,e] = goalGeometry(qHat,g)
% (2.9) — estimated pose only.
d = g-qHat(1:2); rho = hypot(d(1),d(2));
e = mod(atan2(d(2),d(1))-qHat(3)+pi,2*pi)-pi;
end
