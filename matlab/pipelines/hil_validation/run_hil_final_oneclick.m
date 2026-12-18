%% ROBOT DELTA - ONE-CLICK FINAL HIL CAPTURE
% Assumptions:
%   1) encoder_uart_node is ALREADY running in WSL.
%   2) Robot may remain stationary at HOME.
%   3) hil_ros_logger_v4.py and analyze_hil_complete_v4.m are in:
%      the folder given by env ROBOTDELTA_HIL_DIR (default: this folder)
%
% This script:
%   - keeps MATLAB in the model folder (so Simscape STEP geometry resolves)
%   - deletes stale ROS captures/flags
%   - starts the independent ROS logger in WSL
%   - waits until the logger has received its first DigitalTwinState
%   - immediately runs Simulink
%   - stops the logger after Simulink ends
%   - runs the final overlap analyzer

MODEL = 'banDiChuyen_ROS_FIXSUBCRIBER';
TESTDIR = getenv('ROBOTDELTA_HIL_DIR');
if isempty(TESTDIR), TESTDIR = fileparts(mfilename('fullpath')); end
% WSL view of TESTDIR (optional env ROBOTDELTA_HIL_DIR_WSL)
TESTDIR_WSL = getenv('ROBOTDELTA_HIL_DIR_WSL');
if isempty(TESTDIR_WSL) % derive WSL path from the Windows path, e.g. X:\a\b -> /mnt/x/a/b
    TESTDIR_WSL = ['/mnt/' lower(TESTDIR(1)) strrep(TESTDIR(3:end),'\','/')];
end

assert(bdIsLoaded(MODEL), 'Open/load model %s first.', MODEL);

%% Keep current directory at model folder for relative STEP geometry
modelFile = get_param(MODEL,'FileName');
modelFolder = fileparts(modelFile);
cd(modelFolder);
addpath(modelFolder);

fprintf('\n===== FINAL HIL AUTOMATION =====\n');
fprintf('Model folder : %s\n', modelFolder);
fprintf('Mode         : %s\n', get_param(MODEL,'SimulationMode'));
fprintf('Pacing       : %s\n', get_param(MODEL,'EnablePacing'));
fprintf('StopTime     : %s s\n', get_param(MODEL,'StopTime'));

%% Remove stale capture files / flags
filesToDelete = {
    fullfile(TESTDIR,'ros_dt.csv')
    fullfile(TESTDIR,'ros_joint.csv')
    fullfile(TESTDIR,'logger_ready.flag')
    fullfile(TESTDIR,'stop_logger.flag')
    fullfile(TESTDIR,'logger_done.flag')
    fullfile(TESTDIR,'logger_error.txt')
    fullfile(TESTDIR,'hil_logger_console.txt')
};

for k = 1:numel(filesToDelete)
    if isfile(filesToDelete{k})
        delete(filesToDelete{k});
    end
end

%% Clear ONLY old HIL output variables before the new run
clear HIL_DT_TIMESTAMP_RAW HIL_DT_ISNEW ...
      HIL_DT_ACTUAL_CH_RAW HIL_DT_QCMD_RAW ...
      DT_tActual DT_tCmd DT_syncValid DT_dt_us ...
      theta1_real theta2_real theta3_real ...
      theta1_sim theta2_sim theta3_sim

%% Launch independent ROS logger in WSL, detached
loggerCmd = [ ...
    'wsl.exe bash -lc "' ...
    'cd ~/ros2_ws && source install/setup.bash && ' ...
    ['nohup python3 ' TESTDIR_WSL '/hil_ros_logger_v4.py '] ...
    [TESTDIR_WSL ' 180 '] ...
    ['> ' TESTDIR_WSL '/hil_logger_console.txt 2>&1 '] ...
    '< /dev/null &' ...
    '"' ];

fprintf('\nStarting HIL ROS logger...\n');
[status,cmdout] = system(loggerCmd);

if status ~= 0
    error('Failed to launch WSL logger:\n%s', cmdout);
end

%% Wait for first ROS DT frame
readyFile = fullfile(TESTDIR,'logger_ready.flag');
errorFile = fullfile(TESTDIR,'logger_error.txt');

tWait = tic;
while ~isfile(readyFile)
    if isfile(errorFile)
        error('ROS logger failed:\n%s', fileread(errorFile));
    end

    if toc(tWait) > 20
        error(['Logger did not become ready within 20 s. ' ...
               'Check that encoder_uart_node is running.']);
    end
    pause(0.1);
end

readyTs = strtrim(fileread(readyFile));
fprintf('LOGGER READY at MCU timestamp_us = %s\n', readyTs);

%% Small settling time, then start Simulink immediately
pause(0.5);

fprintf('\nStarting Simulink NOW...\n');
tic;
set_param(MODEL,'SimulationCommand','start');

while ~strcmpi(get_param(MODEL,'SimulationStatus'),'stopped')
    pause(0.05);

    if isfile(errorFile)
        error('ROS logger failed during simulation:\n%s', fileread(errorFile));
    end
end

wallTime = toc;
simStopTime = str2double(get_param(MODEL,'StopTime'));

fprintf('Simulink finished.\n');
fprintf('Wall-clock time  = %.3f s\n', wallTime);
fprintf('Real-time factor = %.4f x\n', simStopTime/wallTime);

%% Keep ROS logging for 2 more seconds, then ask it to finalize CSV files
pause(2.0);
stopFile = fullfile(TESTDIR,'stop_logger.flag');
fid = fopen(stopFile,'w');
fprintf(fid,'stop\n');
fclose(fid);

doneFile = fullfile(TESTDIR,'logger_done.flag');

tWait = tic;
while ~isfile(doneFile)
    if isfile(errorFile)
        error('ROS logger failed while finalizing:\n%s', fileread(errorFile));
    end

    if toc(tWait) > 20
        error('Timed out waiting for logger_done.flag');
    end
    pause(0.1);
end

fprintf('\nROS logger finalized:\n%s\n', fileread(doneFile));

%% Verify required Simulink captures exist
requiredVars = {
    'HIL_DT_TIMESTAMP_RAW'
    'HIL_DT_ISNEW'
    'HIL_DT_ACTUAL_CH_RAW'
    'HIL_DT_QCMD_RAW'
};

for k = 1:numel(requiredVars)
    assert(exist(requiredVars{k},'var') == 1, ...
        'Missing Simulink capture variable: %s', requiredVars{k});
end

%% Explicit window check before analysis
R = readtable(fullfile(TESTDIR,'ros_dt.csv'));

rosFirst = double(R.timestamp_us(1));
rosLast  = double(R.timestamp_us(end));

s = double(HIL_DT_TIMESTAMP_RAW.Data(:));
s = s(isfinite(s) & s > 0);

simFirst = s(1);
simLast  = s(end);

fprintf('\n===== AUTOMATIC WINDOW CHECK =====\n');
fprintf('ROS first : %.0f\n',rosFirst);
fprintf('ROS last  : %.0f\n',rosLast);
fprintf('SIM first : %.0f\n',simFirst);
fprintf('SIM last  : %.0f\n',simLast);

fprintf('SIM start - ROS start = %.3f s\n',(simFirst-rosFirst)/1e6);
fprintf('SIM end - ROS end     = %.3f s\n',(simLast-rosLast)/1e6);

validWindow = rosFirst <= simFirst && simLast <= rosLast;

fprintf('Window valid = %d\n', validWindow);
assert(validWindow, ...
    'Capture windows still do not overlap correctly. Do not interpret capture ratio.');

%% Run final analyzer WITHOUT changing MATLAB working folder
fprintf('\nRunning final HIL analyzer...\n');
run(fullfile(TESTDIR,'analyze_hil_complete_v4.m'));
