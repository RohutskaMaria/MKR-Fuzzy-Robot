function p = initialConfig()
% Synthetic engineering fixture, NOT TurtleBot3 hardware parameters.
p.dt = 0.10; p.dtSim = 0.02; p.H = 40; p.goalTol = 0.08;
p.r = 0.035; p.L = 0.16; p.wheelMax = 12;
p.vMax = 0.20; p.wMax = 1.5; p.aV = 0.4; p.aW = 2;
p.aBrake = 0.4; p.tauBrake = 0.1; p.margin = 0.05;
p.bodyRadius = 0.12; p.rangeMin = 0.12; p.rangeMax = 3.5;
p.rhoRef = 1; p.dRef = 0.8; p.nuRef = 0.3; p.dHys = 0.05;
p.nSectors = 12; p.hMin = 0.5; p.sigmaT = 0.08; p.sigmaG = 0.08;
p.dSeg = 0.20; p.cMin = 0.35; p.cRec = 0.6; p.nRec = 2;
p.ageMax = 0.2; p.mMax = 6;
p.useConfidenceArbitration = true; p.useConfidenceLimit = true;
end
