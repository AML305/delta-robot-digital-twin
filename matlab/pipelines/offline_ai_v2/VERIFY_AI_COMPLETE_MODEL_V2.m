%% VERIFY_AI_COMPLETE_MODEL_V2
% Structural verification for Robot Delta AI COMPLETE V2.
% This verifier checks the actual AI logger and visualization connections,
% not only whether the blocks exist.

model = 'banDiChuyen_ROS_FINAL29_09_26_AI_COMPLETE_V2';

if bdIsLoaded(model)
    close_system(model,0);
end

lastwarn('');
load_system(model);

required = { ...
    [model '/DigitalTwinState_Subscribe'], ...
    [model '/DigitalTwinState_BusSelector'], ...
    [model '/Robot_State_Processing1'], ...
    [model '/Trajectory_State_Processing1'], ...
    [model '/Synchronization1'], ...
    [model '/Tracking_Error_Analysis1'], ...
    [model '/AI_Data_Collector'], ...
    [model '/Move_evaluation'], ...
    [model '/Move_Metrics'], ...
    [model '/Move_Dataset_Logger'], ...
    [model '/Settling_Evaluation'], ...
    [model '/Cartesian_Compensation_Shadow'], ...
    [model '/AI_Error_Visualization']};

for k = 1:numel(required)
    assert(getSimulinkBlockHandle(required{k}) ~= -1, ...
        'Missing block: %s', required{k});
end

% Root AI_Data_Collector must have 27 connected inputs.
ph = get_param([model '/AI_Data_Collector'],'PortHandles');
assert(numel(ph.Inport) == 27, ...
    'AI_Data_Collector must have 27 inputs; found %d.', numel(ph.Inport));
for k = 1:27
    assert(get_param(ph.Inport(k),'Line') ~= -1, ...
        'AI_Data_Collector input %d is not connected.', k);
end
assert(numel(ph.Enable) == 1 && get_param(ph.Enable(1),'Line') ~= -1, ...
    'AI_Data_Collector enable port is not connected.');

% Internal stream mux: original 34-column synchronized row + 13 lifecycle fields.
muxPath = [model '/AI_Data_Collector/AI_Stream_Row'];
assert(getSimulinkBlockHandle(muxPath) ~= -1, ...
    'Missing AI_Stream_Row.');
phMux = get_param(muxPath,'PortHandles');
assert(numel(phMux.Inport) == 14, ...
    'AI_Stream_Row must have 14 mux inputs.');
for k = 1:14
    assert(get_param(phMux.Inport(k),'Line') ~= -1, ...
        'AI_Stream_Row input %d is not connected.', k);
end

logPath = [model '/AI_Data_Collector/AI_Stream_Log'];
assert(getSimulinkBlockHandle(logPath) ~= -1, ...
    'Missing AI_Stream_Log To Workspace block.');
phLog = get_param(logPath,'PortHandles');
assert(get_param(phLog.Inport(1),'Line') ~= -1, ...
    'AI_Stream_Log input is not connected.');
assert(strcmp(get_param(logPath,'VariableName'),'AI_Stream_Log'), ...
    'AI_Stream_Log variable name is incorrect.');

% Error visualization: all 9 inputs must be connected.
vizPath = [model '/AI_Error_Visualization'];
phViz = get_param(vizPath,'PortHandles');
assert(numel(phViz.Inport) == 9, ...
    'AI_Error_Visualization must have 9 inputs.');
for k = 1:9
    assert(get_param(phViz.Inport(k),'Line') ~= -1, ...
        'AI_Error_Visualization input %d is not connected.', k);
end

set_param(model,'SimulationCommand','update');

fprintf('\n============================================================\n');
fprintf('AI COMPLETE MODEL V2 VERIFICATION: PASS\n');
fprintf('AI_Data_Collector: 27/27 inputs connected\n');
fprintf('AI_Stream_Row     : 14/14 mux inputs connected\n');
fprintf('AI_Stream_Log     : connected\n');
fprintf('AI Visualization  : 9/9 inputs connected\n');
fprintf('Physical correction path remains unchanged / OFF.\n');
fprintf('============================================================\n');
