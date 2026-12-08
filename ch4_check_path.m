function ch4_check_path()
% Ensure all experiment entry points and core modules resolve to this copy.
root=fileparts(mfilename('fullpath'));
assert(strcmpi(pwd,root),'Set Current Folder to the extracted fuzzy_robot_v1_1_2 folder.');
addpath(root,'-begin'); rehash;
files=dir(fullfile(root,'+robot','*.m'));
for k=1:numel(files)
    [~,name]=fileparts(files(k).name); check(['robot.',name],fullfile(root,'+robot',files(k).name));
end
names={'test_temporal_guard','run_ch4_audit','run_ch4_pilot','run_smoke_tests','test_static_modules','test_final_modules','test_guard_dropout','test_sl_fault_schedule','fr_fault_schedule','fr_slblock','fr_plant_step','run_simulink_check','build_simulink_model','check_environment','check_arbiter','demo_free_space'};
for k=1:numel(names), check(names{k},fullfile(root,[names{k},'.m'])); end
fprintf('Active project files resolve to %s\n',root);
end
function check(name,expected)
actual=which(name);
assert(strcmpi(actual,expected),'Unexpected path for %s: %s',name,actual);
end
