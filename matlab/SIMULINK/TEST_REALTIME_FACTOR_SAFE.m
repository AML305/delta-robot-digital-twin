%% TEST_REALTIME_FACTOR_SAFE.m
% ================================================================
% DELTA ROBOT - SAFE REAL-TIME FACTOR TEST
%
% Test 30 s simulation and measure wall-clock time.
% Model must be stopped before running.
% ================================================================

clc

mdl = 'banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE';

if ~bdIsLoaded(mdl)
    load_system(mdl);
end

% Store current settings
oldStop = get_param(mdl,'StopTime');

fprintf('\n============================================================\n');
fprintf(' REAL-TIME FACTOR TEST - 30 s SIMULATION\n');
fprintf('============================================================\n');

try

    set_param(mdl,'StopTime','30');

    wallStart = tic;

    sim(mdl);

    wall_s = toc(wallStart);

    sim_s = 30.0;

    rtf = sim_s / wall_s;

    fprintf('\nSimulation time : %.3f s\n',sim_s);
    fprintf('Wall-clock time : %.3f s\n',wall_s);
    fprintf('RTF             : %.3f x\n',rtf);

    if rtf >= 0.95
        fprintf('RESULT          : PASS - near real-time.\n');

    elseif rtf >= 0.80
        fprintf(['RESULT          : BORDERLINE - monitoring is possible, ' ...
                 'but optimize more before Step 10 closed-loop.\n']);

    else
        fprintf(['RESULT          : FAIL for real-time closed-loop use. ' ...
                 'Further optimization is required.\n']);
    end

catch ME

    fprintf('\nTEST FAILED WITH MODEL ERROR:\n');
    fprintf('%s\n',ME.message);

    rethrow(ME);

end

% Restore normal continuous setting
set_param(mdl,'StopTime',oldStop);

fprintf('============================================================\n');
