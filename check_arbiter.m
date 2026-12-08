function report = check_arbiter(map)
% Raw and corrected surface diagnostics. No navigation experiment.
if nargin<1, f=robot.buildFis(); map=f.arbMap; end
raw=map.raw; a=map.corrected; tol=1e-6;
rC=nnz(diff(raw,1,2)>tol); rT=nnz(diff(raw,1,1)<-tol);
cC=nnz(diff(a,1,2)>tol); cT=nnz(diff(a,1,1)<-tol);
assert(all(isfinite(a(:))) && all(a(:)>=0 & a(:)<=1));
assert(all(a(:)>=raw(:)-tol));
assert(cC==0 && cT==0,'Corrected arbitration is not monotone');
% Check interpolation at intermediate inputs, not just the calibration nodes.
x=0:0.005:1; [C,T]=meshgrid(x,x);
y=interp2(map.grid,map.grid,a,C,T,'linear');
assert(all(isfinite(y(:))) && all(y(:)>=-tol & y(:)<=1+tol));
assert(nnz(diff(y,1,2)>tol)==0 && nnz(diff(y,1,1)<-tol)==0);
assert(abs(robot.arbiterWeight(map,.35,.67)-interp2(map.grid,map.grid,a,.67,.35))<tol);
assert(isnan(robot.arbiterWeight(map,.5,NaN)));
assert(isnan(robot.arbiterWeight(map,1.01,.5)));
report=struct('rawConfidenceViolations',rC,'rawThreatViolations',rT, ...
    'correctedConfidenceViolations',cC,'correctedThreatViolations',cT, ...
    'maxCorrection',max(a(:)-raw(:)),'meanCorrection',mean(a(:)-raw(:)));
fprintf('Raw confidence violations: %d\n',rC);
fprintf('Raw threat violations: %d\n',rT);
fprintf('Corrected confidence violations: %d\n',cC);
fprintf('Corrected threat violations: %d\n',cT);
fprintf('Max correction: %.6f; mean: %.6f\n',report.maxCorrection,report.meanCorrection);
fprintf('Arbiter grid and interpolation checks: PASS\n');
end
