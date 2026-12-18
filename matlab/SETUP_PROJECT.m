% ROBOT DELTA - FINAL COMPLETE PROJECT SETUP
% Safe setup only: adds current project paths and checks physical AI safety.
% DOES NOT start Simulink and DOES NOT send any command to the robot.

clc;

ROBOTDELTA_ROOT = fileparts(mfilename('fullpath'));
MATLAB_DIR      = fullfile(ROBOTDELTA_ROOT,'MATLAB');
SIMULINK_DIR    = fullfile(ROBOTDELTA_ROOT,'SIMULINK');

addpath(MATLAB_DIR);
addpath(SIMULINK_DIR);

% Generated bus conversion functions required by ROS2 Simulink blocks.
BUS_DIR = fullfile(MATLAB_DIR,'+bus_conv_fcns');
if isfolder(BUS_DIR)
    addpath(MATLAB_DIR); % package root, not the +folder itself
end

% Generated MATLAB ROS2 custom messages (output of ros2genmsg).
% Set env ROBOTDELTA_MSG_GEN_DIR to override; default is the ros2genmsg
% output under <repo>/ros2_ws/src (see matlab/TOOLS/ROS2_MATLAB_MSG_GENERATION).
GEN_MSG_DIR = getenv('ROBOTDELTA_MSG_GEN_DIR');
if isempty(GEN_MSG_DIR)
    GEN_MSG_DIR = fullfile(ROBOTDELTA_ROOT,'..','ros2_ws','src', ...
        'matlab_msg_gen','win64','install','m');
end

if isfolder(GEN_MSG_DIR)
    addpath(GEN_MSG_DIR);
    fprintf('MATLAB ROS2 messages         : PASS\n');
else
    warning(['Generated MATLAB ROS2 message path not found:' newline ...
             '%s' newline ...
             'If this project was moved to another PC, rebuild delta_msgs ' ...
             'using ros2_ws/src/delta_msgs and matlab/TOOLS/ROS2_MATLAB_MSG_GENERATION.'], ...
             GEN_MSG_DIR);
end

rehash toolboxcache;

cfg = AI_CONTINUOUS_CONFIG();

if logical(cfg.physicalCorrectionEnable)
    error('STOP: physicalCorrectionEnable must remain FALSE.');
end

fprintf('\n============================================================\n');
fprintf(' ROBOT DELTA - FINAL COMPLETE PROJECT\n');
fprintf('============================================================\n');
fprintf('Project root                 : %s\n',ROBOTDELTA_ROOT);
fprintf('MATLAB runtime               : %s\n',MATLAB_DIR);
fprintf('Simulink folder              : %s\n',SIMULINK_DIR);
fprintf('Physical correction          : OFF\n');
fprintf('Current model                : %s\n', ...
    fullfile(SIMULINK_DIR, ...
    'banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE.slx'));
fprintf('============================================================\n');

assignin('base','ROBOTDELTA_ROOT',ROBOTDELTA_ROOT);
