function map = calibrateArbiter(fis)
% Engineering candidate: smallest monotone majorant on a uniform grid.
% Rows = threat (increasing), columns = confidence (increasing).
% Raw Mamdani rules, membership functions and centroid are unchanged.
x=0:0.01:1;
[t,c]=ndgrid(x,x);
raw=reshape(evalfis(fis,[t(:),c(:)]),size(t));
assert(all(isfinite(raw(:))) && all(raw(:)>=0 & raw(:)<=1), ...
    'Invalid raw arbitration surface');
corrected=flip(cummax(flip(cummax(raw,1),2),2),2);
map=struct('grid',x,'raw',raw,'corrected',corrected);
end
