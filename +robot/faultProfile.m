function f=faultProfile(name)
% Illustrative pilot levels, NOT calibrated sensor characteristics.
f=struct('sigma',0,'bias',0,'pOut',0,'outAmplitude',0,'pDrop',0);
switch char(name)
    case 'clean'
    case 'noise', f.sigma=.03;
    case 'bias', f.bias=.08;
    case 'outliers', f.pOut=.04; f.outAmplitude=.30;
    case 'dropout', f.pDrop=.01;
    case 'mixed', f.sigma=.03; f.bias=.04; f.pOut=.02; f.outAmplitude=.25; f.pDrop=.005;
    otherwise, error('Unknown fault profile');
end
end
