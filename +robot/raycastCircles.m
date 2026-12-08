function scan = raycastCircles(q,angle,circles,p,t)
% Geometry fixture for 2D LiDAR. circles = [x y radius] at time t.
% Simulator ONLY: do not expose circles or q to controller.
% Sensor origin assumed at platform reference point; mounting transform pending.
% For ideal simulation only, a ray without intersection inside range is
% explicitly confirmed clear. Never infer that from a ROS missing return.
assert(size(circles,2)==3 && all(isfinite(circles(:))) && all(circles(:,3)>0));
a=angle(:); n=numel(a); d=p.rangeMax*ones(n,1); status=2*ones(n,1);
for k=1:size(circles,1)
    o=q(1:2)-circles(k,1:2); radius=circles(k,3);
    b=o(1)*cos(q(3)+a)+o(2)*sin(q(3)+a);
    c=sum(o.^2)-radius^2;
    if c<=0
        % Invalid physical configuration for a platform; retain zero hit.
        hit=zeros(n,1);
    else
        disc=b.^2-c; hit=inf(n,1); idx=disc>=0 & b<0;
        hit(idx)=-b(idx)-sqrt(disc(idx));
    end
    idx=hit>=0 & hit<=d & hit<=p.rangeMax;
    d(idx)=hit(idx); status(idx)=1;
end
scan=struct('angle',a,'z',d,'status',status,'time',t);
end
