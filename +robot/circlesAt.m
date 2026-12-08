function c=circlesAt(sc,t)
% World simulator only. Velocity is not available to the controller.
c=sc.circles; if isempty(c), return; end
c(:,1:2)=c(:,1:2)+sc.velocity.*min(max(t,0),sc.moveTime(:));
end
