function [summary,folder]=run_ch4_pilot(stage)
% Diagnostic / development runs only. No final hypothesis test.
% replay: four seed13 runs; screen: 16; targeted: 80; full: 800.
if nargin<1, stage='replay'; end
stage=char(stage); assert(ismember(string(stage),["replay","screen","targeted","full"]),'Unknown stage');
ch4_check_path(); folder=robot.newResultDir(['ch4_',stage]);
diary(fullfile(folder,'console.txt')); cleanup=onCleanup(@()diary('off')); %#ok<NASGU>
scenes={'offset','blocking','crossing','approaching'};
faults={'noise','bias','outliers','dropout','mixed'};
modes={'M00','M10','M01','M11'};
P=table();
if strcmp(stage,'replay')
    cases={'blocking','clean';'blocking','dropout';'crossing','clean';'crossing','mixed'};
    for i=1:size(cases,1), P=append(P,cases{i,1},cases{i,2},13,'M11'); end
else
    n=10; if strcmp(stage,'screen'), n=2; end
    for i=1:numel(scenes)
        for j=1:numel(faults)
            if ~strcmp(stage,'full') && ~((i==2 && j==4)||(i==3 && j==5)), continue; end
            for k=1:n
                seed=2000+10*((i-1)*numel(faults)+j-1)+k;
                for m=1:numel(modes), P=append(P,scenes{i},faults{j},seed,modes{m}); end
            end
        end
    end
end
P.runId=(1:height(P))'; writetable(P,fullfile(folder,'manifest.csv'));
fprintf('Planned %d DEVELOPMENT runs; stage %s\n',height(P),stage);
fis=robot.buildFis(); summary=table(); reasons=table();
for i=1:height(P)
    scene=char(P.scene(i)); fault=char(P.fault(i)); mode=char(P.mode(i)); seed=P.seed(i);
    stem=fullfile(folder,sprintf('%s_%s_%s_seed%d',scene,mode,fault,seed));
    fprintf('\nRun %d/%d\n',i,height(P));
    try
        clock=tic;
        r=robot.runScenario(robot.pilotScenario(scene),mode,fault,seed,false,'',fis);
        wallSec=toc(clock); % whole MATLAB simulation, NOT controller-cycle latency
        save([stem,'.mat'],'r');
        X=array2table(r.log,'VariableNames',{'time','vCmd','omegaCmd','vAct','omegaAct','confidence','alpha','threat','minClearance','unknownSectors','meanSectorConfidence','injectedOutliers','injectedDropouts','localRecovery'});
        X.status=string(r.status); X.status=X.status(:); writetable(X,[stem,'.csv']);
        st=X.status; dt=diff(r.times); dt=dt(:); zero=abs(X.vCmd)<1e-10 & abs(X.omegaCmd)<1e-10;
        row=robot.summaryRow(r); row.runId=i; row.stage=string(stage); row.wallSec=wallSec;
        row.cycles=height(X); row.zeroCommandSec=sum(dt(zero)); row.zeroTranslationSec=sum(dt(abs(X.vCmd)<1e-10));
        row.noFeasibleCycles=nnz(st=="no feasible candidate"); row.waitingRecoveryCycles=nnz(st=="waiting for recovery");
        row.unknownBehaviorCycles=nnz(st=="unknown"); row.frontUnknownCycles=nnz(st=="front unknown");
        row.dropoutCycles=nnz(X.injectedDropouts>0); row.unknownSectorCycles=nnz(X.unknownSectors>0);
        row.noFeasibleWithDropout=nnz(st=="no feasible candidate" & X.injectedDropouts>0);
        row.noFeasibleWithoutDropout=nnz(st=="no feasible candidate" & X.injectedDropouts==0);
        row.marginViolation=r.minClearance<r.config.margin; row.finalGoalError=norm(r.trajectory(end,1:2)-r.goal);
        j=find(X.minClearance<r.config.margin,1); row.firstMarginViolationSampleEnd=NaN;
        if ~isempty(j), row.firstMarginViolationSampleEnd=r.times(j+1); end
        if isempty(summary), summary=row; else, summary=[summary;row]; end %#ok<AGROW>
        writetable(summary,fullfile(folder,'summary.csv'));
        [names,~,ind]=unique(st);
        for j=1:numel(names)
            z=table(i,string(scene),string(fault),seed,string(mode),names(j),nnz(ind==j),sum(dt(ind==j)), ...
                'VariableNames',{'runId','scene','fault','seed','mode','status','cycles','intervalSec'});
            if isempty(reasons), reasons=z; else, reasons=[reasons;z]; end %#ok<AGROW>
        end
        writetable(reasons,fullfile(folder,'reasons.csv'));
    catch ME
        E=table(i,string(scene),string(fault),seed,string(mode),string(ME.identifier),string(ME.message), ...
            'VariableNames',{'runId','scene','fault','seed','mode','identifier','message'});
        writetable(E,fullfile(folder,'technical_error.csv'));
        fprintf('TECHNICAL ERROR; incomplete series retained: %s\n',folder); rethrow(ME);
    end
end
assert(height(summary)==height(P));
fprintf('Completed %d/%d development runs. Results: %s\n',height(summary),height(P),folder);
disp(summary(:,{'scene','fault','seed','mode','terminal','elapsed','minClearance','noFeasibleCycles','waitingRecoveryCycles'}));
end
function P=append(P,scene,fault,seed,mode)
row=table(string(scene),string(fault),seed,string(mode),'VariableNames',{'scene','fault','seed','mode'});
if isempty(P), P=row; else, P=[P;row]; end
end
