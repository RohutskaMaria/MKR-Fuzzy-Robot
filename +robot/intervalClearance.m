function d=intervalClearance(q0,q1,c0,c1,p)
% Independent evaluator: closest approach over linearly interpolated substep.
% For Euler fixture and piecewise-linear obstacle motion at aligned substeps.
if isempty(c0), d=Inf; return; end
r0=c0(:,1:2)-q0(1:2); r1=c1(:,1:2)-q1(1:2); dr=r1-r0;
a=sum(dr.^2,2); lambda=zeros(size(a)); m=a>0;
lambda(m)=max(0,min(1,-sum(r0(m,:).*dr(m,:),2)./a(m)));
r=r0+lambda.*dr; d=min(hypot(r(:,1),r(:,2))-c0(:,3)-p.bodyRadius);
end
