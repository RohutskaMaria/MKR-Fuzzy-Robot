function result=demo_2d(scene,mode,fault,animate,seed)
% Example: r=demo_2d('crossing','M11','clean',true,13);
if nargin<1, scene='blocking'; end
if nargin<2, mode='M11'; end
if nargin<3, fault='clean'; end
if nargin<4, animate=true; end
if nargin<5, seed=13; end
folder=robot.newResultDir('demo');
result=robot.runScenario(robot.pilotScenario(scene),mode,fault,seed,animate,folder);
writetable(robot.summaryRow(result),fullfile(folder,'summary.csv'));
fprintf('Results: %s\n',folder);
end
