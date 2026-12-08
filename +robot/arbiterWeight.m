function alpha = arbiterWeight(map,threat,confidence)
% Linear interpolation of calibrated Mamdani surface, not a new FIS.
% NaN/out-of-range values must be handled by the caller, never extrapolated.
if ~isscalar(threat) || ~isscalar(confidence) || ...
    ~all(isfinite([threat confidence])) || ...
    any([threat confidence]<0 | [threat confidence]>1)
    alpha=NaN; return;
end
alpha=interp2(map.grid,map.grid,map.corrected,confidence,threat,'linear');
end
