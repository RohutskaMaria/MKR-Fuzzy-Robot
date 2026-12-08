function folder=newResultDir(prefix)
% Preserve all previous outputs; never overwrite a prior run directory.
root=fullfile(pwd,'results'); if ~isfolder(root), mkdir(root); end
base=fullfile(root,[prefix,'_',datestr(now,'yyyymmdd_HHMMSS')]); folder=base; i=1;
while isfolder(folder), i=i+1; folder=sprintf('%s_%d',base,i); end
mkdir(folder);
end
