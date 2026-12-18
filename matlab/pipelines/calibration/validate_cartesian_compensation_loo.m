%% validate_cartesian_compensation_loo.m
% Robot Delta - Offline validation of per-step Cartesian compensation
%
% Purpose
% -------
% Validate whether the measured endpoint bias is repeatable enough to justify
% a Cartesian compensation LUT BEFORE modifying the robot command path.
%
% Error convention from the current model:
%   e_xyz = xyz_cmd - xyz_actual
%
% First-order compensation candidate:
%   xyz_cmd_corrected = xyz_desired + mean(e_xyz)
%
% Validation method:
%   Leave-One-Out (LOO) per move_step_id.
%   For each Move, estimate compensation from the OTHER repetitions of the
%   same move_step_id, then predict residual error:
%
%       residual_predicted = measured_error - compensation_estimate
%
% The current sample is never used to calibrate itself.
%
% This script does NOT send commands and does NOT modify Simulink/STM32.

%% ------------------------------------------------------------------------
% 1. Get Nx30 dataset
% -------------------------------------------------------------------------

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
    error(['Move_Dataset_2D / Move_Dataset not found. ' ...
           'Run analyze_move_dataset first.']);
end

% Keep only valid metrics.
D = D(D(:,7) == 1,:);

assert(~isempty(D), 'No valid Move records found.');

%% ------------------------------------------------------------------------
% 2. Extract endpoint Cartesian error
% -------------------------------------------------------------------------

move_id = D(:,1);
step_id = D(:,2);

% Columns 23:25 = finish_e_x, finish_e_y, finish_e_z
E = D(:,23:25);

N = size(D,1);

%% ------------------------------------------------------------------------
% 3. Leave-One-Out prediction
% -------------------------------------------------------------------------

eligible = false(N,1);

E_res_step = NaN(N,3);
E_res_global = NaN(N,3);

C_step_loo = NaN(N,3);
C_global_loo = NaN(N,3);

for i = 1:N

    % ------------------------------
    % Global compensation baseline
    % ------------------------------
    idx_global = true(N,1);
    idx_global(i) = false;

    if any(idx_global)
        C_global_loo(i,:) = mean(E(idx_global,:),1);
        E_res_global(i,:) = E(i,:) - C_global_loo(i,:);
    end

    % ------------------------------
    % Per-step compensation
    % ------------------------------
    idx_step = (step_id == step_id(i));
    idx_step(i) = false;

    % Need at least one OTHER repetition.
    if any(idx_step)

        eligible(i) = true;

        C_step_loo(i,:) = mean(E(idx_step,:),1);
        E_res_step(i,:) = E(i,:) - C_step_loo(i,:);

    end
end

%% ------------------------------------------------------------------------
% 4. Overall comparison on records eligible for per-step LOO
% -------------------------------------------------------------------------

Eb = E(eligible,:);
Es = E_res_step(eligible,:);
Eg = E_res_global(eligible,:);

norm_before = sqrt(sum(Eb.^2,2));
norm_after_step = sqrt(sum(Es.^2,2));
norm_after_global = sqrt(sum(Eg.^2,2));

mean_norm_before = mean(norm_before);
mean_norm_after_step = mean(norm_after_step);
mean_norm_after_global = mean(norm_after_global);

median_norm_before = median(norm_before);
median_norm_after_step = median(norm_after_step);
median_norm_after_global = median(norm_after_global);

improvement_step_pct = ...
    100.0 * (mean_norm_before - mean_norm_after_step) / mean_norm_before;

improvement_global_pct = ...
    100.0 * (mean_norm_before - mean_norm_after_global) / mean_norm_before;

improved_step_count = nnz(norm_after_step < norm_before);
improved_global_count = nnz(norm_after_global < norm_before);

eligible_count = nnz(eligible);

Overall_Compensation_Validation = table( ...
    eligible_count, ...
    mean_norm_before, ...
    mean_norm_after_step, ...
    mean_norm_after_global, ...
    median_norm_before, ...
    median_norm_after_step, ...
    median_norm_after_global, ...
    improvement_step_pct, ...
    improvement_global_pct, ...
    improved_step_count, ...
    improved_global_count);

%% ------------------------------------------------------------------------
% 5. Per-step LOO validation
% -------------------------------------------------------------------------

steps = unique(step_id);
nStep = numel(steps);

sample_moves = zeros(nStep,1);

mean_norm_before_step = NaN(nStep,1);
mean_norm_after_step = NaN(nStep,1);
mean_norm_after_global_step = NaN(nStep,1);

improvement_step_pct_each = NaN(nStep,1);
improvement_global_pct_each = NaN(nStep,1);

mae_before_x = NaN(nStep,1);
mae_before_y = NaN(nStep,1);
mae_before_z = NaN(nStep,1);

mae_after_x = NaN(nStep,1);
mae_after_y = NaN(nStep,1);
mae_after_z = NaN(nStep,1);

for k = 1:nStep

    idx = (step_id == steps(k));
    sample_moves(k) = nnz(idx);

    idx_loo = idx & eligible;

    if ~any(idx_loo)
        continue;
    end

    e0 = E(idx_loo,:);
    es = E_res_step(idx_loo,:);
    eg = E_res_global(idx_loo,:);

    nb = sqrt(sum(e0.^2,2));
    ns = sqrt(sum(es.^2,2));
    ng = sqrt(sum(eg.^2,2));

    mean_norm_before_step(k) = mean(nb);
    mean_norm_after_step(k) = mean(ns);
    mean_norm_after_global_step(k) = mean(ng);

    improvement_step_pct_each(k) = ...
        100.0 * (mean(nb) - mean(ns)) / mean(nb);

    improvement_global_pct_each(k) = ...
        100.0 * (mean(nb) - mean(ng)) / mean(nb);

    mae_before_x(k) = mean(abs(e0(:,1)));
    mae_before_y(k) = mean(abs(e0(:,2)));
    mae_before_z(k) = mean(abs(e0(:,3)));

    mae_after_x(k) = mean(abs(es(:,1)));
    mae_after_y(k) = mean(abs(es(:,2)));
    mae_after_z(k) = mean(abs(es(:,3)));

end

LOO_PerStep = table( ...
    steps, ...
    sample_moves, ...
    mean_norm_before_step, ...
    mean_norm_after_step, ...
    mean_norm_after_global_step, ...
    improvement_step_pct_each, ...
    improvement_global_pct_each, ...
    mae_before_x, ...
    mae_before_y, ...
    mae_before_z, ...
    mae_after_x, ...
    mae_after_y, ...
    mae_after_z, ...
    'VariableNames', { ...
        'move_step_id', ...
        'sample_moves', ...
        'mean_error_norm_before', ...
        'mean_residual_norm_step_LUT', ...
        'mean_residual_norm_global', ...
        'step_LUT_improvement_pct', ...
        'global_improvement_pct', ...
        'mae_before_x', ...
        'mae_before_y', ...
        'mae_before_z', ...
        'mae_after_step_x', ...
        'mae_after_step_y', ...
        'mae_after_step_z'});

%% ------------------------------------------------------------------------
% 6. Build candidate Cartesian compensation LUT
% -------------------------------------------------------------------------

corr_x = NaN(nStep,1);
corr_y = NaN(nStep,1);
corr_z = NaN(nStep,1);

std_x = NaN(nStep,1);
std_y = NaN(nStep,1);
std_z = NaN(nStep,1);

candidate_valid = false(nStep,1);

for k = 1:nStep

    idx = (step_id == steps(k));
    X = E(idx,:);

    if isempty(X)
        continue;
    end

    corr = mean(X,1);

    corr_x(k) = corr(1);
    corr_y(k) = corr(2);
    corr_z(k) = corr(3);

    if size(X,1) >= 2

        s = std(X,0,1);

        std_x(k) = s(1);
        std_y(k) = s(2);
        std_z(k) = s(3);

        candidate_valid(k) = true;

    end
end

Cartesian_Compensation_Candidate = table( ...
    steps, ...
    sample_moves, ...
    candidate_valid, ...
    corr_x, ...
    corr_y, ...
    corr_z, ...
    std_x, ...
    std_y, ...
    std_z, ...
    'VariableNames', { ...
        'move_step_id', ...
        'sample_moves', ...
        'candidate_valid', ...
        'corr_x', ...
        'corr_y', ...
        'corr_z', ...
        'std_x', ...
        'std_y', ...
        'std_z'});

%% ------------------------------------------------------------------------
% 7. Generate fixed-size LUT for Simulink/STM32 integration
%
% cycle_state is 0..25, so MATLAB index = step_id + 1.
% Row 1 corresponds to step 0.
% -------------------------------------------------------------------------

XYZ_COMP_LUT = zeros(26,3);
XYZ_COMP_VALID = false(26,1);

for k = 1:nStep

    sid = steps(k);

    if sid >= 0 && sid <= 25

        idx = sid + 1;

        if candidate_valid(k)

            XYZ_COMP_LUT(idx,:) = ...
                [corr_x(k), corr_y(k), corr_z(k)];

            XYZ_COMP_VALID(idx) = true;

        end
    end
end

% Step 1 currently has only one sample, therefore it remains disabled.
% All compensation remains globally disabled until explicitly enabled
% after reviewing the LOO validation report.
XYZ_COMP_ENABLE = false;
XYZ_COMP_GAIN = 1.0;

%% ------------------------------------------------------------------------
% 8. Print report
% -------------------------------------------------------------------------

fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - CARTESIAN COMPENSATION LOO VALIDATION\n');
fprintf('============================================================\n');
fprintf('Error convention: xyz_cmd - xyz_actual\n');
fprintf('Candidate sign   : corrected_cmd = desired + compensation\n\n');

fprintf('Eligible Move records              : %d\n', eligible_count);
fprintf('Mean endpoint error norm before    : %.6f\n', mean_norm_before);
fprintf('Mean residual, STEP LUT (LOO)      : %.6f\n', mean_norm_after_step);
fprintf('Mean residual, GLOBAL offset (LOO) : %.6f\n', mean_norm_after_global);
fprintf('STEP LUT improvement               : %.2f %%\n', improvement_step_pct);
fprintf('GLOBAL offset improvement          : %.2f %%\n', improvement_global_pct);
fprintf('Moves improved by STEP LUT         : %d/%d\n', ...
    improved_step_count, eligible_count);
fprintf('Moves improved by GLOBAL offset    : %d/%d\n', ...
    improved_global_count, eligible_count);

fprintf('\nPer-step leave-one-out validation:\n');
disp(LOO_PerStep);

fprintf('\nCandidate Cartesian compensation LUT:\n');
disp(Cartesian_Compensation_Candidate);

fprintf('\nSafety state:\n');
fprintf('  XYZ_COMP_ENABLE = %d\n', XYZ_COMP_ENABLE);
fprintf('  No correction is active yet.\n');

%% ------------------------------------------------------------------------
% 9. Save
% -------------------------------------------------------------------------

writetable(LOO_PerStep, ...
    'Compensation_LOO_PerStep.csv');

writetable(Cartesian_Compensation_Candidate, ...
    'Cartesian_Compensation_Candidate.csv');

save('Cartesian_Compensation_LUT.mat', ...
    'XYZ_COMP_LUT', ...
    'XYZ_COMP_VALID', ...
    'XYZ_COMP_ENABLE', ...
    'XYZ_COMP_GAIN', ...
    'Overall_Compensation_Validation', ...
    'LOO_PerStep', ...
    'Cartesian_Compensation_Candidate');

fprintf('\nSaved:\n');
fprintf('  Compensation_LOO_PerStep.csv\n');
fprintf('  Cartesian_Compensation_Candidate.csv\n');
fprintf('  Cartesian_Compensation_LUT.mat\n');
fprintf('============================================================\n');
