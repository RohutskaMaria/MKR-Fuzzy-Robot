function [summary,folder]=run_final_2d(animate)
% One launch: regression tests plus nominal and fault-injection pilots.
% A timeout/collision is saved as a result, not suppressed or relabeled.
if nargin<1, animate=false; end
folder=robot.newResultDir('validation'); diary(fullfile(folder,'console.txt')); cleanup=onCleanup(@()diary('off')); %#ok<NASGU>
fprintf('Fuzzy Robot v1.0 — development validation\n');
check_environment; run_smoke_tests; test_static_modules; fis=robot.buildFis(); test_final_modules(fis);
cases={'empty','clean';'offset','clean';'blocking','clean';'crossing','clean';'approaching','clean'; ...
    'blocking','noise';'blocking','bias';'blocking','outliers';'blocking','dropout';'crossing','mixed'};
summary=table();
for i=1:size(cases,1)
    r=robot.runScenario(robot.pilotScenario(cases{i,1}),'M11',cases{i,2},13,animate,folder,fis);
    row=robot.summaryRow(r); if i==1, summary=row; else, summary=[summary;row]; end %#ok<AGROW>
    writetable(summary,fullfile(folder,'summary.csv'));
end
nominal=summary.fault=="clean";
nominalPass=all(summary.reached(nominal)&~summary.collision(nominal));
p0=robot.initialConfig(); marginReview=nominal & summary.minClearance<p0.margin;
% Gate is an engineering criterion for a clean pilot, not evidence of robustness.
disp(summary);
fprintf('MATLAB module checks: PASS\n');
if nominalPass, fprintf('Clean navigation pilot: PASS\n'); else, fprintf('Clean navigation pilot: REVIEW (inspect failed scenes before freezing the controller)\n'); end
if any(marginReview)
    fprintf('Clearance REVIEW: nominal scenes below configured margin; not a safety guarantee.\n');
    disp(summary(marginReview,:));
end
fprintf('Fault pilot: completed; inspect all outcomes, including failures.\n');
save(fullfile(folder,'validation.mat'),'summary','nominalPass','marginReview');
fprintf('Results: %s\n',folder);
end
