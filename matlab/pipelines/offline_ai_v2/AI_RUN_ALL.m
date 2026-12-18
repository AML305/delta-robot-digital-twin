%% AI_RUN_ALL
% One-command AI training pipeline AFTER a real data-collection run.
%
% Correct order:
%   1) VERIFY_AI_COMPLETE_MODEL_V2
%   2) Run Simulink + ROS2 + robot to collect continuous stream data
%   3) Stop Simulink
%   4) AI_RUN_ALL

if evalin('base','exist(''AI_Stream_Log'',''var'')') ~= 1
    error(['AI training has not started because no AI_Stream_Log exists yet.' newline ...
           'First run banDiChuyen_ROS_FINAL29_09_26_AI_COMPLETE_V2 with live ROS2/STM32 data,' newline ...
           'execute robot Moves, stop the simulation, and then run AI_RUN_ALL again.']);
end

AI_CHECK_STREAM();
AI_00_plot_stream_errors();
Dataset = AI_01_prepare_dataset();
Results = AI_02_train_models(Dataset);
AI_03_plot_results(Dataset,Results);

fprintf('\nAI PIPELINE COMPLETE.\n');
fprintf('Champion: %s\n',Results.champion);
fprintf('Physical AI correction remains OFF.\n');
