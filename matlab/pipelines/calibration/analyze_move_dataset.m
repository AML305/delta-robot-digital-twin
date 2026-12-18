%% analyze_move_dataset.m
% Robot Delta - Per-Move dataset validation and normalization
% Input:
%   Move_Dataset : output of Simulink Move_Dataset_Logger
%
% Output:
%   Move_Dataset_2D       : N x 30 double matrix
%   Move_Dataset_Table    : N-row table with named columns
%   Move_Dataset_Summary  : struct with integrity results
%   Settling_Status_Summary
%   Per_Step_Summary
%
% This script does NOT modify the Simulink model and does NOT choose
% settling tolerances. It only validates the dataset already collected.

assert(exist('Move_Dataset','var') == 1, ...
    'Move_Dataset does not exist in the base workspace.');

A = Move_Dataset;
sz = size(A);

%% 1) Normalize Simulink logging shape to N x 30
if ndims(A) == 3 && sz(1) == 1 && sz(2) == 30
    % Simulink Array logging of a 1x30 row signal:
    % 1 x 30 x N -> N x 30
    Move_Dataset_2D = reshape(permute(A,[3 2 1]), sz(3), 30);

elseif ismatrix(A) && size(A,2) == 30
    Move_Dataset_2D = A;

elseif ismatrix(A) && size(A,1) == 30
    Move_Dataset_2D = A.';

else
    error('Unexpected Move_Dataset size: %s. Expected 1x30xN or Nx30.', ...
        mat2str(sz));
end

% Keep actual Move records only.
Move_Dataset_2D = Move_Dataset_2D(Move_Dataset_2D(:,1) > 0,:);

%% 2) Column names
names = { ...
    'move_id', ...
    'move_step_id', ...
    'move_start_us', ...
    'move_finish_us', ...
    'move_duration_s', ...
    'sample_count', ...
    'metrics_valid', ...
    'rmse_q1', 'rmse_q2', 'rmse_q3', ...
    'max_abs_q1', 'max_abs_q2', 'max_abs_q3', ...
    'finish_e_q1', 'finish_e_q2', 'finish_e_q3', ...
    'rmse_x', 'rmse_y', 'rmse_z', ...
    'max_abs_x', 'max_abs_y', 'max_abs_z', ...
    'finish_e_x', 'finish_e_y', 'finish_e_z', ...
    'settle_valid', ...
    'settle_time_s', ...
    'settle_confirm_s', ...
    'settle_sample_count', ...
    'settle_status'};

Move_Dataset_Table = array2table(Move_Dataset_2D, ...
    'VariableNames', names);

%% 3) Integrity checks
D = Move_Dataset_2D;
N = size(D,1);

assert(N > 0, 'Move_Dataset contains no valid Move records.');

moveId = D(:,1);
stepId = D(:,2);

idIncreasing = all(diff(moveId) > 0);
idConsecutive = all(diff(moveId) == 1);

durationPositive = all(D(:,5) > 0);
sampleCountPositive = all(D(:,6) > 0);

metricsValidMask = D(:,7) == 1;
metricsValidCount = nnz(metricsValidMask);

metricCols = 8:25;
finiteMetrics = true;
if any(metricsValidMask)
    finiteMetrics = all(all(isfinite(D(metricsValidMask,metricCols))));
end

expectedMoveSteps = [1 2 5 6 7 9 10 13 14 15 17 18 21 22 23 25];
unexpectedSteps = setdiff(unique(stepId).', expectedMoveSteps);

Move_Dataset_Summary = struct();
Move_Dataset_Summary.record_count = N;
Move_Dataset_Summary.first_move_id = moveId(1);
Move_Dataset_Summary.last_move_id = moveId(end);
Move_Dataset_Summary.move_id_strictly_increasing = idIncreasing;
Move_Dataset_Summary.move_id_consecutive = idConsecutive;
Move_Dataset_Summary.duration_positive = durationPositive;
Move_Dataset_Summary.sample_count_positive = sampleCountPositive;
Move_Dataset_Summary.metrics_valid_count = metricsValidCount;
Move_Dataset_Summary.metrics_valid_percent = 100*metricsValidCount/max(N,1);
Move_Dataset_Summary.valid_metric_values_finite = finiteMetrics;
Move_Dataset_Summary.unexpected_move_steps = unexpectedSteps;

%% 4) Settling status summary
statusValues = unique(D(:,30));
statusCount = zeros(size(statusValues));

for k = 1:numel(statusValues)
    statusCount(k) = nnz(D(:,30) == statusValues(k));
end

Settling_Status_Summary = table(statusValues, statusCount, ...
    'VariableNames', {'settle_status','count'});

%% 5) Per-step baseline statistics
uniqueSteps = unique(stepId);
numSteps = numel(uniqueSteps);

step_count = zeros(numSteps,1);
mean_duration_s = NaN(numSteps,1);
mean_sample_count = NaN(numSteps,1);

mean_finish_abs_q1 = NaN(numSteps,1);
mean_finish_abs_q2 = NaN(numSteps,1);
mean_finish_abs_q3 = NaN(numSteps,1);

mean_finish_abs_x = NaN(numSteps,1);
mean_finish_abs_y = NaN(numSteps,1);
mean_finish_abs_z = NaN(numSteps,1);

for k = 1:numSteps
    mask = (stepId == uniqueSteps(k)) & metricsValidMask;
    step_count(k) = nnz(mask);

    if step_count(k) > 0
        mean_duration_s(k) = mean(D(mask,5));
        mean_sample_count(k) = mean(D(mask,6));

        mean_finish_abs_q1(k) = mean(abs(D(mask,14)));
        mean_finish_abs_q2(k) = mean(abs(D(mask,15)));
        mean_finish_abs_q3(k) = mean(abs(D(mask,16)));

        mean_finish_abs_x(k) = mean(abs(D(mask,23)));
        mean_finish_abs_y(k) = mean(abs(D(mask,24)));
        mean_finish_abs_z(k) = mean(abs(D(mask,25)));
    end
end

Per_Step_Summary = table( ...
    uniqueSteps, ...
    step_count, ...
    mean_duration_s, ...
    mean_sample_count, ...
    mean_finish_abs_q1, ...
    mean_finish_abs_q2, ...
    mean_finish_abs_q3, ...
    mean_finish_abs_x, ...
    mean_finish_abs_y, ...
    mean_finish_abs_z, ...
    'VariableNames', { ...
        'move_step_id', ...
        'valid_move_count', ...
        'mean_duration_s', ...
        'mean_sample_count', ...
        'mean_abs_finish_e_q1', ...
        'mean_abs_finish_e_q2', ...
        'mean_abs_finish_e_q3', ...
        'mean_abs_finish_e_x', ...
        'mean_abs_finish_e_y', ...
        'mean_abs_finish_e_z'});

%% 6) Print concise report
fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - MOVE DATASET VALIDATION\n');
fprintf('============================================================\n');
fprintf('Records                    : %d\n', N);
fprintf('Move ID range              : %.0f -> %.0f\n', moveId(1), moveId(end));
fprintf('Move IDs strictly increase : %d\n', idIncreasing);
fprintf('Move IDs consecutive       : %d\n', idConsecutive);
fprintf('All durations > 0          : %d\n', durationPositive);
fprintf('All sample counts > 0      : %d\n', sampleCountPositive);
fprintf('metrics_valid              : %d/%d (%.2f%%)\n', ...
    metricsValidCount, N, Move_Dataset_Summary.metrics_valid_percent);
fprintf('Valid metric values finite : %d\n', finiteMetrics);

if isempty(unexpectedSteps)
    fprintf('Move step IDs              : PASS (only expected motion states)\n');
else
    fprintf('Unexpected move step IDs   : %s\n', mat2str(unexpectedSteps));
end

fprintf('\nSettling status counts:\n');
disp(Settling_Status_Summary);

fprintf('\nPer-step baseline:\n');
disp(Per_Step_Summary);

%% 7) Export clean dataset
writetable(Move_Dataset_Table, 'Move_Dataset_2D.csv');
save('Move_Dataset_Processed.mat', ...
    'Move_Dataset_2D', ...
    'Move_Dataset_Table', ...
    'Move_Dataset_Summary', ...
    'Settling_Status_Summary', ...
    'Per_Step_Summary');

fprintf('\nSaved:\n');
fprintf('  Move_Dataset_2D.csv\n');
fprintf('  Move_Dataset_Processed.mat\n');
fprintf('============================================================\n');
