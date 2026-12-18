%% prepare_cartesian_compensation_shadow.m
% Robot Delta - Selective Cartesian compensation LUT for SHADOW MODE
%
% Purpose:
%   Build a conservative per-move_step_id Cartesian compensation LUT from the
%   leave-one-out validation results.
%
% IMPORTANT:
%   - This script DOES NOT command the robot.
%   - XYZ_COMP_ENABLE remains false.
%   - The LUT is intended for Digital Twin / simulate-before-execute first.
%
% Selection rule:
%   1) at least 5 Move samples,
%   2) candidate_valid == true,
%   3) leave-one-out STEP-LUT improvement >= 20%.
%
% This threshold is a conservative engineering gate for the current dataset,
% not a universal robotics constant.

%% 1) Load results if they are not already in the workspace
if exist('LOO_PerStep','var') ~= 1 || ...
        exist('Cartesian_Compensation_Candidate','var') ~= 1

    assert(isfile('Cartesian_Compensation_LUT.mat'), ...
        ['Cartesian_Compensation_LUT.mat not found. ' ...
         'Run validate_cartesian_compensation_loo first.']);

    S = load('Cartesian_Compensation_LUT.mat');

    LOO_PerStep = S.LOO_PerStep;
    Cartesian_Compensation_Candidate = ...
        S.Cartesian_Compensation_Candidate;
end

%% 2) Selection criteria
MIN_MOVE_SAMPLES = 5;
MIN_LOO_IMPROVEMENT_PCT = 20.0;

steps = Cartesian_Compensation_Candidate.move_step_id;

candidateValid = ...
    Cartesian_Compensation_Candidate.candidate_valid;

sampleMoves = ...
    Cartesian_Compensation_Candidate.sample_moves;

%% 3) Align LOO rows with candidate rows using move_step_id
looImprovement = NaN(height(Cartesian_Compensation_Candidate),1);
looBefore = NaN(height(Cartesian_Compensation_Candidate),1);
looAfter = NaN(height(Cartesian_Compensation_Candidate),1);

for k = 1:height(Cartesian_Compensation_Candidate)

    sid = steps(k);

    idx = find(LOO_PerStep.move_step_id == sid,1);

    if ~isempty(idx)
        looImprovement(k) = ...
            LOO_PerStep.step_LUT_improvement_pct(idx);

        looBefore(k) = ...
            LOO_PerStep.mean_error_norm_before(idx);

        looAfter(k) = ...
            LOO_PerStep.mean_residual_norm_step_LUT(idx);
    end
end

%% 4) Conservative enable mask
selected = ...
    candidateValid & ...
    sampleMoves >= MIN_MOVE_SAMPLES & ...
    isfinite(looImprovement) & ...
    looImprovement >= MIN_LOO_IMPROVEMENT_PCT & ...
    looAfter < looBefore;

%% 5) Build fixed LUT indexed by cycle/move step
% step_id is 0..25, MATLAB row = step_id + 1.
XYZ_COMP_LUT_SHADOW = zeros(26,3);
XYZ_COMP_VALID_SHADOW = false(26,1);

for k = 1:height(Cartesian_Compensation_Candidate)

    sid = steps(k);

    if sid < 0 || sid > 25
        continue;
    end

    if selected(k)

        row = sid + 1;

        XYZ_COMP_LUT_SHADOW(row,1) = ...
            Cartesian_Compensation_Candidate.corr_x(k);

        XYZ_COMP_LUT_SHADOW(row,2) = ...
            Cartesian_Compensation_Candidate.corr_y(k);

        XYZ_COMP_LUT_SHADOW(row,3) = ...
            Cartesian_Compensation_Candidate.corr_z(k);

        XYZ_COMP_VALID_SHADOW(row) = true;
    end
end

%% 6) Safety state
% Keep OFF until Digital Twin simulate-before-execute is validated.
XYZ_COMP_ENABLE = false;

% Gain is defined now for later commissioning, but has no effect while OFF.
XYZ_COMP_GAIN = 1.0;

%% 7) Explain why each step is accepted/rejected
reason = strings(height(Cartesian_Compensation_Candidate),1);

for k = 1:numel(reason)

    if ~candidateValid(k)
        reason(k) = "REJECT: insufficient repeatability samples";

    elseif sampleMoves(k) < MIN_MOVE_SAMPLES
        reason(k) = "REJECT: sample count below gate";

    elseif ~isfinite(looImprovement(k))
        reason(k) = "REJECT: no valid LOO result";

    elseif looImprovement(k) < MIN_LOO_IMPROVEMENT_PCT
        reason(k) = "REJECT: LOO improvement below 20%";

    elseif ~(looAfter(k) < looBefore(k))
        reason(k) = "REJECT: LOO residual did not improve";

    else
        reason(k) = "SELECTED: shadow compensation candidate";
    end
end

Shadow_Compensation_Selection = table( ...
    steps, ...
    sampleMoves, ...
    candidateValid, ...
    looBefore, ...
    looAfter, ...
    looImprovement, ...
    selected, ...
    Cartesian_Compensation_Candidate.corr_x, ...
    Cartesian_Compensation_Candidate.corr_y, ...
    Cartesian_Compensation_Candidate.corr_z, ...
    reason, ...
    'VariableNames', { ...
        'move_step_id', ...
        'sample_moves', ...
        'candidate_valid', ...
        'loo_error_before', ...
        'loo_residual_after', ...
        'loo_improvement_pct', ...
        'selected', ...
        'corr_x', ...
        'corr_y', ...
        'corr_z', ...
        'reason'});

%% 8) Print concise report
fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - CARTESIAN COMPENSATION SHADOW LUT\n');
fprintf('============================================================\n');
fprintf('Selection gate:\n');
fprintf('  sample_moves >= %d\n', MIN_MOVE_SAMPLES);
fprintf('  LOO improvement >= %.1f %%\n', MIN_LOO_IMPROVEMENT_PCT);
fprintf('  LOO residual must be lower than original error\n\n');

disp(Shadow_Compensation_Selection);

selectedSteps = ...
    Shadow_Compensation_Selection.move_step_id( ...
        Shadow_Compensation_Selection.selected);

fprintf('\nSelected move_step_id values:\n');
disp(selectedSteps.');

fprintf('XYZ_COMP_ENABLE = %d\n', XYZ_COMP_ENABLE);
fprintf('No compensation is being sent to the physical robot.\n');

%% 9) Save
writetable(Shadow_Compensation_Selection, ...
    'Shadow_Compensation_Selection.csv');

save('Cartesian_Compensation_Shadow.mat', ...
    'XYZ_COMP_LUT_SHADOW', ...
    'XYZ_COMP_VALID_SHADOW', ...
    'XYZ_COMP_ENABLE', ...
    'XYZ_COMP_GAIN', ...
    'MIN_MOVE_SAMPLES', ...
    'MIN_LOO_IMPROVEMENT_PCT', ...
    'Shadow_Compensation_Selection');

fprintf('\nSaved:\n');
fprintf('  Shadow_Compensation_Selection.csv\n');
fprintf('  Cartesian_Compensation_Shadow.mat\n');
fprintf('============================================================\n');
