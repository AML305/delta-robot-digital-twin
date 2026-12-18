%% build_calibration_baseline.m
% Robot Delta - Step 7 preliminary calibration baseline
%
% Uses the validated per-Move dataset created by analyze_move_dataset.m.
%
% IMPORTANT:
%   Tracking_Error_Analysis1 defines:
%       e_q   = q_cmd   - q_actual
%       e_xyz = xyz_cmd - xyz_actual
%
% Therefore, under a simple repeatable static-bias model:
%       actual ~= command - bias
% the first-order correction to the desired command is:
%       command_corrected = command_desired + mean(error)
%
% This script DOES NOT apply compensation to STM32 or Simulink.
% It only estimates signed per-step bias and repeatability so the
% compensation architecture can be chosen safely.

%% 1) Get Nx30 dataset
if exist('Move_Dataset_2D','var') == 1
    D = Move_Dataset_2D;

elseif exist('Move_Dataset','var') == 1
    A = Move_Dataset;
    sz = size(A);

    if ndims(A) == 3 && sz(1) == 1 && sz(2) == 30
        D = reshape(permute(A,[3 2 1]), sz(3), 30);
    elseif ismatrix(A) && size(A,2) == 30
        D = A;
    elseif ismatrix(A) && size(A,1) == 30
        D = A.';
    else
        error('Unexpected Move_Dataset size: %s', mat2str(sz));
    end

    D = D(D(:,1) > 0,:);
else
    error(['Neither Move_Dataset_2D nor Move_Dataset exists. ' ...
           'Run analyze_move_dataset first.']);
end

%% 2) Keep only valid Move metrics
valid = D(:,7) == 1;
D = D(valid,:);

assert(~isempty(D), 'No metrics_valid == 1 records found.');

%% 3) Known motion-state labels from current A->B->C->A firmware
step_ids = [1 2 5 6 7 9 10 13 14 15 17 18 21 22 23 25];

step_names = { ...
    'Home -> A1'
    'A1 -> A2'
    'A2 -> A1'
    'A1 -> B1'
    'B1 -> B2'
    'B2 -> B1'
    'B1 -> B2'
    'B2 -> B1'
    'B1 -> C1'
    'C1 -> C2'
    'C2 -> C1'
    'C1 -> C2'
    'C2 -> C1'
    'C1 -> A1'
    'A1 -> A2'
    'A2 -> A1'};

%% 4) Allocate results
nStep = numel(step_ids);

count = zeros(nStep,1);

mean_eq = NaN(nStep,3);
std_eq  = NaN(nStep,3);

mean_exyz = NaN(nStep,3);
std_exyz  = NaN(nStep,3);

mean_rmse_q = NaN(nStep,3);
mean_rmse_xyz = NaN(nStep,3);

mean_max_q = NaN(nStep,3);
mean_max_xyz = NaN(nStep,3);

mean_duration_s = NaN(nStep,1);
mean_sample_count = NaN(nStep,1);

%% 5) Compute signed bias and repeatability per motion state
for k = 1:nStep
    mask = D(:,2) == step_ids(k);
    X = D(mask,:);

    count(k) = size(X,1);

    if isempty(X)
        continue;
    end

    % Signed finish error:
    % q columns 14:16
    % xyz columns 23:25
    mean_eq(k,:) = mean(X(:,14:16),1);
    mean_exyz(k,:) = mean(X(:,23:25),1);

    if size(X,1) >= 2
        std_eq(k,:) = std(X(:,14:16),0,1);
        std_exyz(k,:) = std(X(:,23:25),0,1);
    end

    mean_rmse_q(k,:) = mean(X(:,8:10),1);
    mean_rmse_xyz(k,:) = mean(X(:,17:19),1);

    mean_max_q(k,:) = mean(X(:,11:13),1);
    mean_max_xyz(k,:) = mean(X(:,20:22),1);

    mean_duration_s(k) = mean(X(:,5));
    mean_sample_count(k) = mean(X(:,6));
end

%% 6) First-order correction proposal
% Since e = command - actual:
% command_corrected = desired + mean(e)
%
% These are ESTIMATES ONLY; do not apply joint and Cartesian corrections
% simultaneously, otherwise the same bias can be compensated twice.
corr_q = mean_eq;
corr_xyz = mean_exyz;

%% 7) Norms for compact comparison
bias_q_norm = sqrt(sum(mean_eq.^2,2));
bias_xyz_norm = sqrt(sum(mean_exyz.^2,2));

std_q_norm = sqrt(sum(std_eq.^2,2));
std_xyz_norm = sqrt(sum(std_exyz.^2,2));

%% 8) Build result table
Calibration_PerStep = table( ...
    step_ids(:), ...
    string(step_names), ...
    count, ...
    mean_duration_s, ...
    mean_sample_count, ...
    mean_eq(:,1), mean_eq(:,2), mean_eq(:,3), ...
    std_eq(:,1), std_eq(:,2), std_eq(:,3), ...
    mean_exyz(:,1), mean_exyz(:,2), mean_exyz(:,3), ...
    std_exyz(:,1), std_exyz(:,2), std_exyz(:,3), ...
    bias_q_norm, bias_xyz_norm, ...
    std_q_norm, std_xyz_norm, ...
    corr_q(:,1), corr_q(:,2), corr_q(:,3), ...
    corr_xyz(:,1), corr_xyz(:,2), corr_xyz(:,3), ...
    'VariableNames', { ...
        'move_step_id', ...
        'move_name', ...
        'sample_moves', ...
        'mean_duration_s', ...
        'mean_sample_count', ...
        'mean_finish_e_q1', ...
        'mean_finish_e_q2', ...
        'mean_finish_e_q3', ...
        'std_finish_e_q1', ...
        'std_finish_e_q2', ...
        'std_finish_e_q3', ...
        'mean_finish_e_x', ...
        'mean_finish_e_y', ...
        'mean_finish_e_z', ...
        'std_finish_e_x', ...
        'std_finish_e_y', ...
        'std_finish_e_z', ...
        'bias_q_norm', ...
        'bias_xyz_norm', ...
        'std_q_norm', ...
        'std_xyz_norm', ...
        'corr_q1_proposed', ...
        'corr_q2_proposed', ...
        'corr_q3_proposed', ...
        'corr_x_proposed', ...
        'corr_y_proposed', ...
        'corr_z_proposed'});

%% 9) Destination/approach groups with duplicated motion states
% These pairs should be similar if the behavior is repeatable:
%   A1->A2 : steps 2 and 23
%   A2->A1 : steps 5 and 25
%   B1->B2 : steps 7 and 10
%   B2->B1 : steps 9 and 13
%   C1->C2 : steps 15 and 18
%   C2->C1 : steps 17 and 21
pairA = [2 23; 5 25; 7 10; 9 13; 15 18; 17 21];
pairNames = { ...
    'A1 -> A2'
    'A2 -> A1'
    'B1 -> B2'
    'B2 -> B1'
    'C1 -> C2'
    'C2 -> C1'};

nPair = size(pairA,1);
delta_bias_q = NaN(nPair,3);
delta_bias_xyz = NaN(nPair,3);

for k = 1:nPair
    i1 = find(step_ids == pairA(k,1),1);
    i2 = find(step_ids == pairA(k,2),1);

    delta_bias_q(k,:) = mean_eq(i1,:) - mean_eq(i2,:);
    delta_bias_xyz(k,:) = mean_exyz(i1,:) - mean_exyz(i2,:);
end

Repeated_Path_Comparison = table( ...
    string(pairNames), ...
    pairA(:,1), ...
    pairA(:,2), ...
    delta_bias_q(:,1), ...
    delta_bias_q(:,2), ...
    delta_bias_q(:,3), ...
    delta_bias_xyz(:,1), ...
    delta_bias_xyz(:,2), ...
    delta_bias_xyz(:,3), ...
    sqrt(sum(delta_bias_q.^2,2)), ...
    sqrt(sum(delta_bias_xyz.^2,2)), ...
    'VariableNames', { ...
        'motion', ...
        'step_a', ...
        'step_b', ...
        'delta_mean_e_q1', ...
        'delta_mean_e_q2', ...
        'delta_mean_e_q3', ...
        'delta_mean_e_x', ...
        'delta_mean_e_y', ...
        'delta_mean_e_z', ...
        'delta_q_norm', ...
        'delta_xyz_norm'});

%% 10) Print report
fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - STEP 7 CALIBRATION BASELINE\n');
fprintf('============================================================\n');
fprintf('Error convention: command - actual\n');
fprintf('First-order compensation sign: command_corrected = desired + mean(error)\n');
fprintf('NOTE: do NOT apply q and xyz compensation simultaneously.\n\n');

disp(Calibration_PerStep(:, { ...
    'move_step_id','move_name','sample_moves', ...
    'mean_finish_e_q1','mean_finish_e_q2','mean_finish_e_q3', ...
    'std_finish_e_q1','std_finish_e_q2','std_finish_e_q3', ...
    'mean_finish_e_x','mean_finish_e_y','mean_finish_e_z', ...
    'std_finish_e_x','std_finish_e_y','std_finish_e_z', ...
    'bias_q_norm','bias_xyz_norm'}));

fprintf('\nRepeated-path comparison:\n');
disp(Repeated_Path_Comparison);

fprintf('\nImportant:\n');
fprintf('  Step 1 has only one sample in the current dataset, so its repeatability\n');
fprintf('  cannot be estimated from this run alone.\n');
fprintf('  The other states can be used as a preliminary calibration baseline,\n');
fprintf('  but compensation should be validated in a separate run before closing\n');
fprintf('  the loop.\n');

%% 11) Save
writetable(Calibration_PerStep, 'Calibration_PerStep.csv');
writetable(Repeated_Path_Comparison, 'Calibration_RepeatedPath.csv');

save('Calibration_Baseline.mat', ...
    'Calibration_PerStep', ...
    'Repeated_Path_Comparison', ...
    'corr_q', ...
    'corr_xyz', ...
    'step_ids', ...
    'step_names');

fprintf('\nSaved:\n');
fprintf('  Calibration_PerStep.csv\n');
fprintf('  Calibration_RepeatedPath.csv\n');
fprintf('  Calibration_Baseline.mat\n');
fprintf('============================================================\n');
