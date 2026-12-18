%% PATCH_SIMSCAPE_LATEST_QACTUAL.m
% Feed the REAL robot q_actual from /delta/digital_twin_state directly
% into the EXISTING Simscape subsystem DeltaRobot_ROS_ZERO.
%
% IMPORTANT:
% - Does NOT replace the user's Simscape robot.
% - Does NOT use the standalone 3-D DeltaRobotRT visualization.
% - Online Simscape uses latest-state semantics (no replay backlog).
% - AI/CSV can still keep the full 100-Hz timestamped data path separately.

clc

%% 1) Resolve model
mdl = bdroot;

if isempty(mdl)
    mdl = 'banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE';
    if ~bdIsLoaded(mdl)
        load_system(mdl);
    end
end

if ~strcmp(get_param(mdl,'SimulationStatus'),'stopped')
    error('Stop the Simulink model before running this patch.');
end

modelFile = get_param(mdl,'FileName');
if isempty(modelFile)
    error('Cannot determine model file.');
end

fprintf('\n============================================================\n');
fprintf(' PATCH SIMSCAPE <- REAL ROBOT q_actual\n');
fprintf('============================================================\n');
fprintf('Model: %s\n',modelFile);

%% 2) Backup
folder = fileparts(modelFile);
backupFolder = fullfile(folder,'BACKUP_BEFORE_SIMSCAPE_QACTUAL');

if ~exist(backupFolder,'dir')
    mkdir(backupFolder);
end

stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
[~,base,ext] = fileparts(modelFile);
backupFile = fullfile(backupFolder,[base '_BEFORE_QACTUAL_' stamp ext]);

copyfile(modelFile,backupFile);
fprintf('Backup: %s\n',backupFile);

%% 3) Required blocks
dtSub   = [mdl '/DigitalTwinState_Subscribe'];
dtBus   = [mdl '/DigitalTwinState_BusSelector'];
robotSS = [mdl '/DeltaRobot_ROS_ZERO'];

required = {dtSub,dtBus,robotSS};
for k = 1:numel(required)
    if getSimulinkBlockHandle(required{k}) == -1
        error('Missing block: %s',required{k});
    end
end

%% 4) Keep the validated ROS2 QoS configuration
set_param(dtSub, ...
    'sampleTime','0.001', ...
    'QOSHistory','Keep last', ...
    'QOSDepth','1000', ...
    'QOSReliability','Reliable', ...
    'QOSDurability','Volatile');

fprintf('\nDigitalTwinState subscriber:\n');
fprintf('  Topic       = /delta/digital_twin_state\n');
fprintf('  Sample time = 0.001 s\n');
fprintf('  Depth       = 1000\n');
fprintf('  Reliable / Volatile\n');

%% 5) Rewire the EXISTING Simscape robot
% BusSelector outputs in this model:
%   Out 1 = timestamp_us
%   Out 2 = joint_angle_1_rad
%   Out 3 = joint_angle_2_rad
%   Out 4 = joint_angle_3_rad
%
% DeltaRobot_ROS_ZERO inputs:
%   In 1 = theta1
%   In 2 = theta2
%   In 3 = theta3

pDT    = get_param(dtBus,'PortHandles');
pRobot = get_param(robotSS,'PortHandles');

if numel(pDT.Outport) < 4
    error('DigitalTwinState_BusSelector does not expose q_actual outputs 2..4.');
end

if numel(pRobot.Inport) ~= 3
    error('DeltaRobot_ROS_ZERO must have exactly 3 input ports.');
end

% Delete only the existing lines that terminate at the 3 robot inputs.
for k = 1:3
    lineH = get_param(pRobot.Inport(k),'Line');
    if lineH ~= -1
        delete_line(lineH);
    end
end

% Direct latest q_actual -> Simscape theta1/theta2/theta3.
add_line(mdl,pDT.Outport(2),pRobot.Inport(1),'autorouting','on');
add_line(mdl,pDT.Outport(3),pRobot.Inport(2),'autorouting','on');
add_line(mdl,pDT.Outport(4),pRobot.Inport(3),'autorouting','on');

fprintf('\nSimscape input source changed:\n');
fprintf('  theta1 <- joint_angle_1_rad\n');
fprintf('  theta2 <- joint_angle_2_rad\n');
fprintf('  theta3 <- joint_angle_3_rad\n');
fprintf('  Source <- /delta/digital_twin_state (same frame as timestamp_us)\n');

%% 6) Keep stable solver configuration
% Previous fixed-step / local-solver attempts caused closed-loop
% kinematic constraint failures, so do NOT re-enable those settings.
set_param(mdl, ...
    'SolverType','Variable-step', ...
    'Solver','ode15s', ...
    'RelTol','1e-3', ...
    'StopTime','inf', ...
    'EnablePacing','off');

% Force Multibody local solver OFF when exposed.
allBlocks = find_system(robotSS, ...
    'LookUnderMasks','all', ...
    'FollowLinks','off', ...
    'Type','Block');

for k = 1:numel(allBlocks)
    b = allBlocks{k};
    try
        rb = get_param(b,'ReferenceBlock');
    catch
        rb = '';
    end

    if contains(strrep(rb,newline,' '),'Solver Configuration')
        try
            set_param(b,'MultibodyUseLocalSolver','off');
        catch
        end
    end
end

%% 7) Save
save_system(mdl);

fprintf('\n============================================================\n');
fprintf(' PATCH COMPLETE\n');
fprintf('============================================================\n');
fprintf('The virtual robot is STILL DeltaRobot_ROS_ZERO (Simscape).\n');
fprintf('It is now driven by q_actual from the same DigitalTwinState frame.\n');
fprintf('\nONLINE rule:\n');
fprintf('  Simscape = newest available physical pose (no FIFO replay backlog)\n');
fprintf('  AI/CSV   = full timestamped 100-Hz data path\n');
fprintf('\nNext: Ctrl+D, then RUN with the real robot connected.\n');
fprintf('============================================================\n');
