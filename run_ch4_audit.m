function folder=run_ch4_audit()
% Development diagnostics only; unchanged v1.1.1 core.
ch4_check_path(); folder=robot.newResultDir('ch4_audit');
diary(fullfile(folder,'console.txt')); cleanup=onCleanup(@()diary('off')); %#ok<NASGU>
fprintf('Chapter 4 audit, original v1.1.1 core\n');
check_environment; run_smoke_tests; test_static_modules; test_final_modules; test_sl_fault_schedule;
T=test_guard_dropout(); writetable(T,fullfile(folder,'guard_dropout.csv'));
% Controlled test: identical clear synthetic observation, change only missing
% beam direction, candidate command and configured obstacle speed bound.
sc=robot.pilotScenario('crossing'); p=sc.p; a=-pi+(0:359)'*2*pi/360;
clean=robot.raycastCircles([0 0 0],a,zeros(0,3),p,0);
commands=[0 0;.1 0;0 .5]; angles=[0,1:30:360];
P=table();
for speed=[0,p.obstacleSpeedMax]
    pp=p; pp.obstacleSpeedMax=speed;
    for i=1:numel(angles)
        s=clean; j=angles(i); deg=NaN;
        if j>0, s.z(j)=NaN; s.status(j)=0; deg=a(j)*180/pi; end
        for k=1:size(commands,1)
            [ok,rel]=robot.predictManeuver(s,[0 0],commands(k,:),pp,0);
            row=table(speed,j,deg,commands(k,1),commands(k,2),ok,nnz(rel), ...
                'VariableNames',{'obstacleSpeedBound','missingBeam','missingAngleDeg','vCmd','omegaCmd','accepted','checkedSectorsUntilReturn'});
            if isempty(P), P=row; else, P=[P;row]; end %#ok<AGROW>
        end
    end
end
writetable(P,fullfile(folder,'guard_probe.csv'));
% Export exact parameters independently of any completed navigation run.
scenes={'empty','offset','blocking','crossing','approaching'};
faults={'clean','noise','bias','outliers','dropout','mixed'};
for i=1:numel(scenes), configs(i)=robot.pilotScenario(scenes{i}); end %#ok<AGROW>
for i=1:numel(faults), profiles(i)=robot.faultProfile(faults{i}); end %#ok<AGROW>
F=struct2table(profiles); F.profile=string(faults(:));
writetable(F,fullfile(folder,'fault_profiles.csv'));
save(fullfile(folder,'configuration.mat'),'configs','profiles','faults','scenes');
fprintf('AUDIT COMPLETE (not navigation evidence): %s\n',folder);
end
