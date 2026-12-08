function p=configureMode(p,mode)
% All methods share physical bounds, scan geometry and stale-data protection.
p.mode=char(mode); p.useConfidenceArbitration=false; p.useConfidenceLimit=false;
p.filterBehavior=false; p.thresholdController=false; p.constantSlow=false;
switch p.mode
    case 'M11', p.useConfidenceArbitration=true; p.useConfidenceLimit=true;
    case 'M10', p.useConfidenceArbitration=true;
    case 'M01', p.useConfidenceLimit=true;
    case 'M00' % fixed FIS; equivalent to B1
    case 'B0', p.thresholdController=true;
    case 'B2', p.filterBehavior=true;
    case 'B3', p.constantSlow=true;
    otherwise, error('Unknown controller mode: %s',p.mode);
end
end
