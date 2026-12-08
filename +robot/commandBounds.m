function [ok,reason] = commandBounds(u,vActual,cRel,D,p)
% Scalar/drive checks (2.4),(2.17)-(2.19). NOT geometric maneuver approval.
ok=false; reason='invalid';
if ~all(isfinite([u,vActual,D])) || D<0 || numel(u)~=2, return; end
v=u(1); w=u(2);
if v<0 || v>p.vMax || abs(w)>p.wMax, reason='speed'; return; end
if p.useConfidenceLimit
    if ~isfinite(cRel) || cRel<0 || cRel>1 || v>p.vMax*cRel+1e-12
        reason='confidence'; return;
    end
end
if max(abs([v-p.L*w/2,v+p.L*w/2]))>p.r*p.wheelMax+1e-12
    reason='wheel'; return;
end
vCheck=max([vActual,v,0]);
if vCheck*p.tauBrake+vCheck^2/(2*p.aBrake)>D+1e-12
    reason='braking'; return;
end
ok=true; reason='scalar checks only';
end
