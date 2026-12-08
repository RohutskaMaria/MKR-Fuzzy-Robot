function ok=historyWedgeCovered(h,mid,da,r0,r1,p)
% Sufficient coverage test for the entire current annular wedge slice.
% Enclose it in a disk; expand by maximum obstacle displacement since
% previous scan. Check all intersected previous free wedges. Approximate
% sensing model, NOT a formal physical safety guarantee.
rm=(r0+r1)/2;
R=sqrt(max([0,r0^2+rm^2-2*r0*rm*cos(da/2), ...
    r1^2+rm^2-2*r1*rm*cos(da/2)]))+p.obstacleSpeedMax*h.dt;
phi=mid+h.heading;
center=h.origin+rm*[cos(phi),sin(phi)];
d=hypot(center(1),center(2)); phi=atan2(center(2),center(1));
b=max(0,abs(mod(phi-h.mid+pi,2*pi)-pi)-h.da/2);
proj=d*cos(b); disc=R^2-(d*sin(b)).^2;
outer=proj+sqrt(max(0,disc));
use=disc>=0 & outer>=0;
ok=any(use)&&all(h.valid(use))&&all(outer(use)<=h.lim(use)+1e-12);
end
