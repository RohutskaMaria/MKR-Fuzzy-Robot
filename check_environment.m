function check_environment()
% Run in MATLAB. No license identifiers or user data collected.
fprintf('MATLAB %s; %s\n',version,computer);
ver
fprintf('Fuzzy API present: %d\n',exist('mamfis','file')>0 || exist('mamfis','class')>0);
fprintf('Simulink API present: %d\n',exist('sim','file')>0);
fprintf('ROS 2 API present: %d\n',exist('ros2node','file')>0);
try
    f=robot.buildFis(); disp(evalfis(f.arb,[0.5 0.5]));
    fprintf('FIS smoke: OK\n');
catch ME
    fprintf('FIS smoke: FAILED: %s\n',ME.message); rethrow(ME);
end
end
