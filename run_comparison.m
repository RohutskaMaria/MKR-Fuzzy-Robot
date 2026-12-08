function [summary,folder]=run_comparison(seeds)
% Development comparison only; no significance claims or final sample size.
if nargin<1, seeds=13; end
assert(isnumeric(seeds)&&~isempty(seeds)&&all(isfinite(seeds(:)))&&all(seeds(:)>=0 & seeds(:)==floor(seeds(:)) & seeds(:)<2^32));
assert(numel(unique(seeds(:)))==numel(seeds),'Use distinct seeds');
folder=robot.newResultDir('comparison'); diary(fullfile(folder,'console.txt')); cleanup=onCleanup(@()diary('off')); %#ok<NASGU>
fis=robot.buildFis(); modes={'B0','M00','B2','B3','M10','M01','M11'}; scenes={'blocking','crossing'}; summary=table();
for j=1:numel(scenes)
    for k=1:numel(seeds)
        for i=1:numel(modes)
            r=robot.runScenario(robot.pilotScenario(scenes{j}),modes{i},'mixed',seeds(k),false,folder,fis);
            row=robot.summaryRow(r); if isempty(summary), summary=row; else, summary=[summary;row]; end %#ok<AGROW>
            writetable(summary,fullfile(folder,'summary.csv'));
        end
    end
end
disp(summary); fprintf('Pilot comparison only. Results: %s\n',folder);
end
