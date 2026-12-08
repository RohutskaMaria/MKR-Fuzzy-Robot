function [mdl,filename]=build_simulink_model(scene,mode,fault,seed)
% Build a real editable .slx locally; no hand-drawn substitute.
if nargin<1, scene='empty'; end
if nargin<2, mode='M11'; end
if nargin<3, fault='clean'; end
if nargin<4, seed=13; end
assert(isscalar(seed)&&isfinite(seed)&&seed>=0&&seed==floor(seed),'Seed must be a nonnegative integer');
sc=robot.pilotScenario(scene); p=robot.configureMode(sc.p,mode);
f=robot.faultProfile(fault); sensor=struct('p',p,'fault',f,'seed',seed, ...
    'draws',fr_fault_schedule(p,f,seed));
root=fileparts(mfilename('fullpath')); addpath(root); load_system('simulink');
outdir=fullfile(root,'models'); if ~isfolder(outdir), mkdir(outdir); end
base=sprintf('FuzzyRobot2D_%s_%s_%s_s%d',char(scene),char(mode),char(fault),seed);
mdl=base; i=1;
while bdIsLoaded(mdl)||isfile(fullfile(outdir,[mdl,'.slx']))
    mdl=sprintf('%s_%d',base,i); i=i+1;
end
filename=fullfile(outdir,[mdl,'.slx']); new_system(mdl);
w=get_param(mdl,'ModelWorkspace'); w.DataSource='Model File'; assignin(w,'frScenario',sc); assignin(w,'frP',p);
assignin(w,'frSensor',sensor); assignin(w,'frGoal',sc.goal(:));
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(p.dt,17), ...
    'StartTime','0','StopTime',num2str(p.H),'SimulationMode','normal','ReturnWorkspaceOutputs','on');
addRole(mdl,'World and LiDAR','world','frScenario',[95 80 240 135]);
addRole(mdl,'Sensor faults','sensor','frSensor',[310 80 455 135]);
addRole(mdl,'Ideal odometry','odometry','frP',[310 200 455 270]);
addRole(mdl,'Fuzzy control','controller','frP',[540 65 710 260]);
addRole(mdl,'Differential drive','plant','frScenario',[805 90 965 225]);
addRole(mdl,'Independent evaluation','evaluator','frP',[1045 210 1210 275]);
add_block('simulink/Sources/Constant',[mdl '/Goal'],'Value','frGoal','Position',[355 315 415 345]);
add_block('simulink/Sinks/Stop Simulation',[mdl '/Stop at terminal'],'Position',[1270 195 1320 225]);
connect(mdl,'World and LiDAR/1','Sensor faults/1','ideal scan');
connect(mdl,'Sensor faults/1','Fuzzy control/1','observed scan');
connect(mdl,'Ideal odometry/1','Fuzzy control/2','estimated pose');
connect(mdl,'Ideal odometry/2','Fuzzy control/3','estimated velocity');
connect(mdl,'Goal/1','Fuzzy control/4','goal');
connect(mdl,'Fuzzy control/1','Differential drive/1','v omega');
connect(mdl,'Fuzzy control/2','Differential drive/2','goal stop');
connect(mdl,'Differential drive/1','World and LiDAR/1','');
connect(mdl,'Differential drive/1','Ideal odometry/1','');
connect(mdl,'Differential drive/2','Ideal odometry/2','');
connect(mdl,'Differential drive/3','Independent evaluation/1','metrics');
connect(mdl,'Independent evaluation/1','Stop at terminal/1','');
logger(mdl,'Pose log','slPose','Differential drive/1',[1040 35 1160 65]);
logger(mdl,'Velocity log','slVelocity','Differential drive/2',[1040 90 1160 120]);
logger(mdl,'Command log','slCommand','Fuzzy control/1',[795 305 915 335]);
logger(mdl,'Controller diagnostics','slDiagnostics','Fuzzy control/3',[795 365 935 395]);
logger(mdl,'Evaluation log','slMetrics','Independent evaluation/2',[1260 270 1380 300]);
% Model file stores model-workspace configuration; functions are in project root.
save_system(mdl,filename); open_system(mdl);
fprintf('Model generated: %s\n',filename);
end
function addRole(mdl,name,role,parameter,pos)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[mdl '/' name], ...
    'FunctionName','fr_slblock','Parameters',sprintf('''%s'',%s',role,parameter),'Position',pos);
end
function connect(mdl,src,dst,name)
h=add_line(mdl,src,dst,'autorouting','on'); if ~isempty(name), set_param(h,'Name',name); end
end
function logger(mdl,name,var,src,pos)
add_block('simulink/Sinks/To Workspace',[mdl '/' name],'VariableName',var, ...
    'SaveFormat','Timeseries','Position',pos);
connect(mdl,src,[name '/1'],'');
end
