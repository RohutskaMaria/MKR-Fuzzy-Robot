function report = inspect_arbiter(showPlot)
% Compare original and adjusted Mamdani surface; save engineering artifacts.
if nargin<1, showPlot=true; end
f=robot.buildFis(); map=f.arbMap; report=check_arbiter(map);
if ~isfolder('results'), mkdir('results'); end
save(fullfile('results','arbiter_diagnostics.mat'),'map','report');
if showPlot
    fig=figure('Name','Arbiter calibration','Color','w');
    tiledlayout(1,2);
    nexttile; surf(map.grid,map.grid,map.raw,'EdgeColor','none');
    xlabel('Confidence'); ylabel('Threat'); zlabel('Alpha'); title('Original Mamdani');
    zlim([0 1]); clim([0 1]); colorbar; view(135,30);
    nexttile; surf(map.grid,map.grid,map.corrected,'EdgeColor','none');
    xlabel('Confidence'); ylabel('Threat'); zlabel('Alpha'); title('Monotone candidate');
    zlim([0 1]); clim([0 1]); colorbar; view(135,30);
    savefig(fig,fullfile('results','arbiter_surfaces.fig'));
    exportgraphics(fig,fullfile('results','arbiter_surfaces.png'),'Resolution',300);
end
end
