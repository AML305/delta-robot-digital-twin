function Step9 = AI_05_preexecute_predict_plan(PlannedTrajectory)
% AI_05_preexecute_predict_plan
% Robot Delta - Step 9 AI pre-execution predictor.
%
% PURPOSE
% -------
% Use the FROZEN TCN model on a PLANNED command trajectory BEFORE sending
% that trajectory to the physical robot.
%
% This function performs NO training and sends NO command to STM32.
%
% REQUIRED INPUT
% --------------
% PlannedTrajectory may be a struct or table containing:
%
%   t_s          : N x 1 synchronized/planned time in seconds
%   q_cmd_rad    : N x 3 planned joint command [q1 q2 q3] in rad
%   xyz_cmd_mm   : N x 3 planned Cartesian command [x y z] in mm
%   move_id      : N x 1 Move ID
%   move_step_id : N x 1 Move/step identifier
%
% If no input is supplied, the function reads PlannedTrajectory from the
% MATLAB base workspace.
%
% OUTPUT
% ------
% Step9.xyz_cmd_original_mm
% Step9.predicted_future_error_mm
% Step9.xyz_cmd_corrected_candidate_mm
% Step9.prediction_valid
% Step9.predicted_target_index
%
% IMPORTANT TIMING
% ----------------
% The trained TCN uses:
%   history window = AI_Error_Model.windowLen
%   future horizon = AI_Error_Model.horizonLen
%
% Prediction produced from history ending at sample k belongs to:
%   sample k + horizonLen
%
% Therefore compensation is assigned to the FUTURE command sample, not to
% the current sample.
%
% SAFETY
% ------
% physicalEnable remains false. This function is for Step 9
% simulate-before-execute only.

if nargin < 1
    if evalin('base','exist(''PlannedTrajectory'',''var'')') ~= 1
        error([ ...
            'PlannedTrajectory was not supplied and does not exist in the base workspace.' newline ...
            'Create the planned command trajectory first, with fields:' newline ...
            '  t_s, q_cmd_rad, xyz_cmd_mm, move_id, move_step_id']);
    end
    PlannedTrajectory = evalin('base','PlannedTrajectory');
end

assert(isfile('AI_Error_Model.mat'), ...
    'AI_Error_Model.mat not found.');

S = load('AI_Error_Model.mat','AI_Error_Model');
M = S.AI_Error_Model;

assert(strcmpi(M.modelType,'TCN'), ...
    'The current Step 9 predictor expects the frozen champion model to be TCN.');

%% ------------------------------------------------------------
% 1) Normalize input plan
%% ------------------------------------------------------------
if istable(PlannedTrajectory)
    P = PlannedTrajectory;

    required = {'t_s','q_cmd_rad','xyz_cmd_mm','move_id','move_step_id'};
    for k = 1:numel(required)
        assert(ismember(required{k},P.Properties.VariableNames), ...
            'Missing table variable: %s',required{k});
    end

    t = double(P.t_s);
    qCmd = double(P.q_cmd_rad);
    xyzCmd = double(P.xyz_cmd_mm);
    moveId = double(P.move_id);
    stepId = double(P.move_step_id);

elseif isstruct(PlannedTrajectory)
    required = {'t_s','q_cmd_rad','xyz_cmd_mm','move_id','move_step_id'};
    for k = 1:numel(required)
        assert(isfield(PlannedTrajectory,required{k}), ...
            'Missing struct field: %s',required{k});
    end

    t = double(PlannedTrajectory.t_s);
    qCmd = double(PlannedTrajectory.q_cmd_rad);
    xyzCmd = double(PlannedTrajectory.xyz_cmd_mm);
    moveId = double(PlannedTrajectory.move_id);
    stepId = double(PlannedTrajectory.move_step_id);

else
    error('PlannedTrajectory must be a struct or table.');
end

t = t(:);
moveId = moveId(:);
stepId = stepId(:);

N = numel(t);

assert(isequal(size(qCmd),[N 3]),'q_cmd_rad must be N x 3.');
assert(isequal(size(xyzCmd),[N 3]),'xyz_cmd_mm must be N x 3.');
assert(numel(moveId) == N,'move_id must contain N values.');
assert(numel(stepId) == N,'move_step_id must contain N values.');
assert(all(isfinite(t)) && all(isfinite(qCmd(:))) && all(isfinite(xyzCmd(:))), ...
    'Plan contains NaN/Inf.');
assert(all(diff(t) >= 0),'t_s must be monotonic nondecreasing.');

windowLen = double(M.windowLen);
horizonLen = double(M.horizonLen);

%% ------------------------------------------------------------
% 2) Build EXACTLY the 22 command-side features used during training
%% ------------------------------------------------------------
pred = NaN(N,3);
predValid = false(N,1);
predSourceIndex = NaN(N,1);

uniqueMoves = unique(moveId,'stable');

sequenceBatch = cell(0,1);
targetIndices = zeros(0,1);
sourceIndices = zeros(0,1);

for m = 1:numel(uniqueMoves)

    mid = uniqueMoves(m);
    idx = find(moveId == mid);

    if numel(idx) < windowLen + horizonLen
        continue;
    end

    tm = t(idx);
    qm = qCmd(idx,:);
    xm = xyzCmd(idx,:);

    dq = zeros(size(qm));
    dx = zeros(size(xm));

    for k = 2:numel(idx)
        dt = tm(k)-tm(k-1);
        if dt > 0 && isfinite(dt)
            dq(k,:) = (qm(k,:)-qm(k-1,:))/dt;
            dx(k,:) = (xm(k,:)-xm(k-1,:))/dt;
        else
            dq(k,:) = dq(k-1,:);
            dx(k,:) = dx(k-1,:);
        end
    end

    if numel(idx) >= 2
        dq(1,:) = dq(2,:);
        dx(1,:) = dx(2,:);
    end

    moveStartXYZ = xm(1,:);
    moveTargetXYZ = xm(end,:);
    moveDirection = moveTargetXYZ - moveStartXYZ;

    trajectoryTime = tm - tm(1);

    F = [ ...
        qm, ...                                          % q_cmd: 3
        xm, ...                                          % xyz_cmd: 3
        dq, ...                                          % dq_cmd: 3
        dx, ...                                          % dxyz_cmd: 3
        trajectoryTime, ...                              % 1
        repmat(moveDirection,numel(idx),1), ...          % 3
        repmat(moveStartXYZ,numel(idx),1), ...           % 3
        repmat(moveTargetXYZ,numel(idx),1)];             % 3

    assert(size(F,2) == 22,'Feature count mismatch.');

    % History ending at local sample e predicts local sample e+horizonLen.
    lastEnd = numel(idx) - horizonLen;

    for e = windowLen:lastEnd
        s = e-windowLen+1;
        targetLocal = e+horizonLen;

        seq = F(s:e,:).';

        if all(isfinite(seq(:)))
            sequenceBatch{end+1,1} = seq; %#ok<AGROW>
            targetIndices(end+1,1) = idx(targetLocal); %#ok<AGROW>
            sourceIndices(end+1,1) = idx(e); %#ok<AGROW>
        end
    end
end

assert(~isempty(sequenceBatch), ...
    'No valid Step 9 TCN windows could be generated from the planned trajectory.');

%% ------------------------------------------------------------
% 3) Frozen TCN prediction - NO TRAINING
%% ------------------------------------------------------------
miniBatch = min(64,max(8,floor(numel(sequenceBatch)/10)));

Yhat = predict(M.model,sequenceBatch,'MiniBatchSize',miniBatch);
Yhat = double(Yhat);

assert(size(Yhat,2) == 3,'TCN output must contain [e_x e_y e_z].');

for i = 1:size(Yhat,1)
    j = targetIndices(i);

    % If multiple histories map to the same future point, use the most recent
    % history. In this dense sliding-window construction each future sample
    % normally receives one prediction.
    pred(j,:) = Yhat(i,:);
    predValid(j) = true;
    predSourceIndex(j) = sourceIndices(i);
end

%% ------------------------------------------------------------
% 4) Candidate corrected Cartesian command
%
% e_xyz = xyz_cmd - xyz_actual
% therefore first-order candidate:
% xyz_corrected = xyz_desired + predicted_error
%% ------------------------------------------------------------
xyzCorrected = xyzCmd;

xyzCorrected(predValid,:) = ...
    xyzCmd(predValid,:) + pred(predValid,:);

%% ------------------------------------------------------------
% 5) Result
%% ------------------------------------------------------------
Step9 = struct();

Step9.modelType = M.modelType;
Step9.windowLen = windowLen;
Step9.horizonLen = horizonLen;
Step9.medianTrainingDt = double(M.medianDt);
Step9.horizonTrainingSeconds = horizonLen*double(M.medianDt);

Step9.t_s = t;
Step9.move_id = moveId;
Step9.move_step_id = stepId;

Step9.q_cmd_rad = qCmd;
Step9.xyz_cmd_original_mm = xyzCmd;

Step9.predicted_future_error_mm = pred;
Step9.prediction_valid = predValid;
Step9.prediction_source_index = predSourceIndex;
Step9.predicted_target_index = find(predValid);

Step9.xyz_cmd_corrected_candidate_mm = xyzCorrected;

Step9.predictionCoveragePct = 100*nnz(predValid)/N;
Step9.maxPredictedCorrectionNorm_mm = ...
    max(vecnorm(pred(predValid,:),2,2));

Step9.physicalEnable = false;
Step9.readyForIKSimscape = all(isfinite(xyzCorrected(:)));

%% ------------------------------------------------------------
% 6) Report
%% ------------------------------------------------------------
fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - STEP 9 TCN PRE-EXECUTION PREDICTION\n');
fprintf('============================================================\n');
fprintf('NO training performed.\n');
fprintf('NO command sent to STM32.\n');
fprintf('Model                     : %s\n',M.modelType);
fprintf('Planned samples           : %d\n',N);
fprintf('Planned Moves             : %d\n',numel(uniqueMoves));
fprintf('History window            : %d samples\n',windowLen);
fprintf('Prediction horizon        : %d samples (~%.3f s at training rate)\n', ...
    horizonLen,Step9.horizonTrainingSeconds);
fprintf('Prediction coverage       : %.2f %%\n',Step9.predictionCoveragePct);
fprintf('Max predicted correction  : %.6f mm\n', ...
    Step9.maxPredictedCorrectionNorm_mm);
fprintf('Ready for IK/Simscape     : %d\n',Step9.readyForIKSimscape);
fprintf('Physical correction       : OFF\n');
fprintf('============================================================\n');

%% ------------------------------------------------------------
% 7) Visualize planned vs AI-corrected candidate
%% ------------------------------------------------------------
outDir = fullfile(pwd,'AI_STEP9_PREEXECUTE_RESULTS');
if ~exist(outDir,'dir')
    mkdir(outDir);
end

axisNames = {'x','y','z'};

f1 = figure('Name','Step 9 planned vs AI-corrected trajectory');
tiledlayout(3,1,'TileSpacing','compact');

for k = 1:3
    nexttile;
    plot(t,xyzCmd(:,k),'LineWidth',1.1); hold on;
    plot(t,xyzCorrected(:,k),'--','LineWidth',1.1);
    grid on;
    ylabel(sprintf('%s (mm)',axisNames{k}));

    if k == 1
        title('Step 9 pre-execution candidate: planned vs TCN-corrected Cartesian command');
        legend('Original planned command','AI-corrected candidate','Location','best');
    end
end

xlabel('Planned time (s)');
exportgraphics(f1, ...
    fullfile(outDir,'Step9_Planned_vs_AI_Corrected.png'), ...
    'Resolution',180);

f2 = figure('Name','Step 9 predicted future error');
tiledlayout(3,1,'TileSpacing','compact');

for k = 1:3
    nexttile;
    plot(t,pred(:,k),'LineWidth',1.0);
    grid on;
    ylabel(sprintf('pred %s error (mm)',axisNames{k}));
    if k == 1
        title('Frozen TCN predicted future Cartesian error');
    end
end

xlabel('Planned time (s)');
exportgraphics(f2, ...
    fullfile(outDir,'Step9_Predicted_Error.png'), ...
    'Resolution',180);

%% ------------------------------------------------------------
% 8) Save for the next Step 9 stage: IK + Simscape
%% ------------------------------------------------------------
save('AI_Step9_PreExecute_Prediction.mat','Step9','-v7.3');

fprintf('Saved: AI_Step9_PreExecute_Prediction.mat\n');
fprintf('Plots: %s\n',outDir);
fprintf('\nNEXT INPUT FOR DIGITAL TWIN:\n');
fprintf('  Step9.xyz_cmd_corrected_candidate_mm\n');
fprintf('This must go through IK + Digital Twin/Simscape BEFORE any STM32 command.\n');

end
