function T=diagnose_pilot(folder)
% Read existing v1.0 logs. No new simulation, no changes to parameters.
if nargin<1, folder=uigetdir(pwd,'Select validation or comparison results'); end
assert(~isequal(folder,0)&&isfolder(folder),'Select a results folder');
f=dir(fullfile(folder,'*_seed*.csv')); assert(~isempty(f),'No scenario CSV logs found');
T=table();
for k=1:numel(f)
    x=readtable(fullfile(folder,f(k).name),'TextType','string');
    required={'status','vCmd','omegaCmd','unknownSectors','injectedDropouts'};
    if ~all(ismember(required,x.Properties.VariableNames)), continue; end
    st=string(x.status); n=height(x); assert(n>0);
    row=table(string(f(k).name),n,nnz(abs(x.vCmd)<1e-10 & abs(x.omegaCmd)<1e-10), ...
        nnz(st=="no feasible candidate"),nnz(st=="unknown"), ...
        nnz(st=="waiting for recovery"),nnz(st=="front unknown"), ...
        nnz(x.injectedDropouts>0),nnz(x.unknownSectors>0), ...
        'VariableNames',{'file','cycles','zeroCommand','noFeasible','unknownBehavior','waitingRecovery','frontUnknown','cyclesWithDropouts','cyclesWithUnknownSectors'});
    if isempty(T), T=row; else, T=[T;row]; end %#ok<AGROW>
    fprintf('\n%s\n',f(k).name); [names,~,ii]=unique(st); disp(table(names,accumarray(ii,1),'VariableNames',{'status','cycles'}));
end
assert(~isempty(T),'No matching logs'); disp(T); writetable(T,fullfile(folder,'diagnostics.csv'));
end
