function h=guardHistory(oldScan,oldPose,scan,qHat,p)
% Previous raw scan, in its own frame. No modification of measured data.
h=[];
if isempty(oldScan)||isempty(oldPose), return; end
dt=scan.time-oldScan.time;
if ~isfinite(dt)||dt<=0||dt>p.ageMax+1e-12, return; end
if numel(oldPose)~=3 || any(~isfinite(oldPose)), return; end
s=robot.sectorFeatures(oldScan,p); a=oldScan.angle(:); z=oldScan.z(:);
n=numel(a); da=2*pi/n; next=[2:n,1]';
valid=s.valid & s.valid(next); lim=min(z,z(next))*cos(da/2); lim(~valid)=0;
% Transform current sensor origin and orientation to previous sensor frame.
d=qHat(1:2)-oldPose(1:2); c=cos(oldPose(3)); ss=sin(oldPose(3));
h=struct('origin',[c*d(1)+ss*d(2),-ss*d(1)+c*d(2)], ...
    'heading',qHat(3)-oldPose(3),'dt',dt,'mid',a+da/2, ...
    'da',da,'valid',valid,'lim',lim);
end
