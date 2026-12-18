function Shadow = AI_04_validate_frozen_shadow_new_run(AI_Stream_Log)
% AI_04_validate_frozen_shadow_new_run
% Robot Delta - validate the FROZEN trained AI model on a NEW robot run.
%
% IMPORTANT:
%   - NO retraining.
%   - Uses AI_Error_Model.mat exactly as previously trained.
%   - Uses a new AI_Stream_Log collected from STM32 + encoder -> ROS2 -> Simulink.
%   - Physical correction remains OFF.
%
% Training/deployment convention:
%   e_xyz = xyz_cmd - xyz_actual
%   predicted compensation = predicted future e_xyz
%   predicted residual      = measured future e_xyz - predicted e_xyz
%
% For the current TCN:
%   input window  = 20 samples ~= 0.20 s
%   horizon       = 5 samples  ~= 0.05 s
%   features      = 22 command-side/planned features
%
% Usage after collecting a NEW run:
%   Shadow = AI_04_validate_frozen_shadow_new_run();
%
% Output:
%   AI_FROZEN_SHADOW_RESULTS/...
%   AI_Frozen_Shadow_Validation.mat

if nargin < 1
    if evalin('base','exist(''AI_Stream_Log'',''var'')') ~= 1
        error(['AI_Stream_Log does not exist in base workspace.' newline ...
               'Collect a NEW run with the AI_COMPLETE_V2 Simulink model first.']);
    end
    AI_Stream_Log = evalin('base','AI_Stream_Log');
end

assert(isfile('AI_Error_Model.mat'), ...
    'AI_Error_Model.mat not found. Train the model first.');

S = load('AI_Error_Model.mat','AI_Error_Model');
M = S.AI_Error_Model;

assert(isfield(M,'modelType') && isfield(M,'model'), ...
    'AI_Error_Model.mat is invalid.');

assert(strcmpi(M.modelType,'TCN'), ...
    'This validator currently expects the trained champion to be TCN.');

%% ------------------------------------------------------------
% 1) Normalize raw AI stream
%% ------------------------------------------------------------
A = double(AI_Stream_Log);
sz = size(A);

if ndims(A) == 3 && sz(1) == 1 && sz(2) == 47
    A = reshape(permute(A,[3 2 1]),sz(3),47);
elseif ismatrix(A) && size(A,2) == 47
    % already N x 47
elseif ismatrix(A) && size(A,1) == 47
    A = A.';
else
    error('Unexpected AI_Stream_Log size: %s.',mat2str(sz));
end

finiteCore = all(isfinite(A(:,1:21)),2);
valid = finiteCore & A(:,41) > 0 & A(:,40) == 1;
A = A(valid,:);

assert(size(A,1) >= 50,'Too few valid motion samples.');

[~,ord] = sort(A(:,1),'ascend');
A = A(ord,:);

windowLen = double(M.windowLen);
horizonLen = double(M.horizonLen);

assert(windowLen >= 2 && horizonLen >= 1,'Invalid trained model window/horizon.');

%% ------------------------------------------------------------
% 2) Rebuild EXACTLY the same 22 command-side features
%% ------------------------------------------------------------
X = cell(0,1);
Y = zeros(0,3);
targetTime = zeros(0,1);
sampleMoveId = zeros(0,1);
sampleStepId = zeros(0,1);

moveId = A(:,41);
uniqueMoves = unique(moveId,'stable');

for m = 1:numel(uniqueMoves)
    mid = uniqueMoves(m);
    idx = find(moveId == mid);
    R = A(idx,:);

    if size(R,1) < (windowLen + horizonLen + 1)
        continue;
    end

    t = R(:,1);
    qCmd = R(:,2:4);
    xyzCmd = R(:,8:10);
    eXYZ = R(:,17:19);

    dqCmd = zeros(size(qCmd));
    dxyzCmd = zeros(size(xyzCmd));

    for k = 2:size(R,1)
        dtk = t(k)-t(k-1);
        if dtk > 0 && isfinite(dtk)
            dqCmd(k,:) = (qCmd(k,:)-qCmd(k-1,:))/dtk;
            dxyzCmd(k,:) = (xyzCmd(k,:)-xyzCmd(k-1,:))/dtk;
        else
            dqCmd(k,:) = dqCmd(k-1,:);
            dxyzCmd(k,:) = dxyzCmd(k-1,:);
        end
    end

    if size(R,1) >= 2
        dqCmd(1,:) = dqCmd(2,:);
        dxyzCmd(1,:) = dxyzCmd(2,:);
    end

    % These are PLANNED Move descriptors. For offline shadow validation
    % they are recovered from the completed command stream. In Step 9
    % simulate-before-execute they must come from the planned Move itself.
    startXYZ = xyzCmd(1,:);
    targetXYZ = xyzCmd(end,:);
    moveDir = targetXYZ - startXYZ;

    F = [ ...
        qCmd, ...
        xyzCmd, ...
        dqCmd, ...
        dxyzCmd, ...
        R(:,36), ...
        repmat(moveDir,size(R,1),1), ...
        repmat(startXYZ,size(R,1),1), ...
        repmat(targetXYZ,size(R,1),1)];

    assert(size(F,2) == 22,'Feature count mismatch.');

    lastStart = size(R,1) - windowLen - horizonLen + 1;

    % Use stride = 1 for dense independent-run validation.
    for s = 1:lastStart
        e = s + windowLen - 1;
        targetIdx = e + horizonLen;

        seq = F(s:e,:).';

        if all(isfinite(seq(:))) && all(isfinite(eXYZ(targetIdx,:)))
            X{end+1,1} = seq; %#ok<AGROW>
            Y(end+1,:) = eXYZ(targetIdx,:); %#ok<AGROW>
            targetTime(end+1,1) = R(targetIdx,1); %#ok<AGROW>
            sampleMoveId(end+1,1) = mid; %#ok<AGROW>
            sampleStepId(end+1,1) = R(targetIdx,43); %#ok<AGROW>
        end
    end
end

assert(~isempty(X),'No shadow-validation windows generated.');

%% ------------------------------------------------------------
% 3) Warn if this looks like the same Move set used for training
%% ------------------------------------------------------------
overlapMoves = [];
if isfile('AI_Sequence_Dataset.mat')
    D = load('AI_Sequence_Dataset.mat','Dataset');
    if isfield(D,'Dataset')
        oldMoves = unique([ ...
            D.Dataset.trainMoves(:); ...
            D.Dataset.valMoves(:); ...
            D.Dataset.testMoves(:)]);
        overlapMoves = intersect(unique(sampleMoveId),oldMoves);
    end
end

if ~isempty(overlapMoves)
    warning(['New-run validation contains %d Move IDs also present in the old ' ...
             'training/validation/test dataset. Prefer a completely new run.'], ...
             numel(overlapMoves));
end

%% ------------------------------------------------------------
% 4) Frozen TCN inference - NO TRAINING
%% ------------------------------------------------------------
miniBatch = min(64,max(8,floor(numel(X)/10)));
P = predict(M.model,X,'MiniBatchSize',miniBatch);

assert(isequal(size(P),size(Y)), ...
    'TCN prediction size mismatch.');

Rai = Y - P;

rawNorm = vecnorm(Y,2,2);
aiNorm  = vecnorm(Rai,2,2);

meanRaw = mean(rawNorm);
meanAI  = mean(aiNorm);
improveAI = 100*(meanRaw-meanAI)/meanRaw;

%% ------------------------------------------------------------
% 5) Optional old per-step LUT baseline
%% ------------------------------------------------------------
lutAvailable = false;
meanLUT = NaN;
improveLUT = NaN;
Plut = zeros(size(Y));

if isfile('Cartesian_Compensation_Shadow.mat')
    L = load('Cartesian_Compensation_Shadow.mat');
    if isfield(L,'XYZ_COMP_LUT_SHADOW') && ...
       isfield(L,'XYZ_COMP_VALID_SHADOW')

        for i = 1:size(Y,1)
            sid = round(sampleStepId(i));
            if sid >= 0 && sid <= 25 && logical(L.XYZ_COMP_VALID_SHADOW(sid+1))
                Plut(i,:) = L.XYZ_COMP_LUT_SHADOW(sid+1,:);
            end
        end

        Rlut = Y - Plut;
        meanLUT = mean(vecnorm(Rlut,2,2));
        improveLUT = 100*(meanRaw-meanLUT)/meanRaw;
        lutAvailable = true;
    end
end

%% ------------------------------------------------------------
% 6) Metrics
%% ------------------------------------------------------------
rmse = sqrt(mean((Y-P).^2,1));
mae  = mean(abs(Y-P),1);
r2 = NaN(1,3);

for k = 1:3
    den = sum((Y(:,k)-mean(Y(:,k))).^2);
    if den > 0
        r2(k) = 1 - sum((Y(:,k)-P(:,k)).^2)/den;
    end
end

Shadow = struct();
Shadow.modelType = M.modelType;
Shadow.windowLen = windowLen;
Shadow.horizonLen = horizonLen;
Shadow.sampleCount = size(Y,1);
Shadow.moveIds = unique(sampleMoveId,'stable');
Shadow.moveCount = numel(Shadow.moveIds);
Shadow.overlapOldMoveIds = overlapMoves;
Shadow.YMeasuredFuture = Y;
Shadow.YPredictedFuture = P;
Shadow.residualAI = Rai;
Shadow.targetTime = targetTime;
Shadow.moveId = sampleMoveId;
Shadow.stepId = sampleStepId;
Shadow.rmseXYZ = rmse;
Shadow.maeXYZ = mae;
Shadow.r2XYZ = r2;
Shadow.meanRawNorm = meanRaw;
Shadow.meanAIResidualNorm = meanAI;
Shadow.aiImprovementPct = improveAI;
Shadow.lutAvailable = lutAvailable;
Shadow.meanLUTResidualNorm = meanLUT;
Shadow.lutImprovementPct = improveLUT;
Shadow.physicalEnable = false;

%% ------------------------------------------------------------
% 7) Report
%% ------------------------------------------------------------
fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - FROZEN TCN SHADOW VALIDATION (NEW RUN)\n');
fprintf('============================================================\n');
fprintf('NO retraining performed.\n');
fprintf('Model                     : %s\n',M.modelType);
fprintf('Validation windows        : %d\n',Shadow.sampleCount);
fprintf('Usable Moves              : %d\n',Shadow.moveCount);
fprintf('Prediction horizon        : %d samples (~%.3f s)\n', ...
    horizonLen,horizonLen*double(M.medianDt));
fprintf('Mean raw future |e_xyz|   : %.6f mm\n',meanRaw);
if lutAvailable
    fprintf('LUT residual mean norm    : %.6f mm (%.2f%% improvement)\n', ...
        meanLUT,improveLUT);
end
fprintf('Frozen TCN residual       : %.6f mm (%.2f%% improvement)\n', ...
    meanAI,improveAI);
fprintf('RMSE [ex ey ez]           : [%.6f %.6f %.6f] mm\n',rmse);
fprintf('MAE  [ex ey ez]           : [%.6f %.6f %.6f] mm\n',mae);
fprintf('R^2  [ex ey ez]           : [%.4f %.4f %.4f]\n',r2);
fprintf('Physical AI correction    : OFF\n');
fprintf('============================================================\n');

%% ------------------------------------------------------------
% 8) Plots
%% ------------------------------------------------------------
outDir = fullfile(pwd,'AI_FROZEN_SHADOW_RESULTS');
if ~exist(outDir,'dir')
    mkdir(outDir);
end

names = {'e_x','e_y','e_z'};

f1 = figure('Name','Frozen TCN measured vs predicted');
tiledlayout(3,1,'TileSpacing','compact');

for k = 1:3
    nexttile;
    plot(targetTime,Y(:,k),'LineWidth',1.0); hold on;
    plot(targetTime,P(:,k),'--','LineWidth',1.2);
    grid on;
    ylabel(sprintf('%s (mm)',names{k}));
    if k == 1
        title('New-run frozen TCN: measured vs predicted future error');
        legend('Measured','Frozen TCN','Location','best');
    end
end
xlabel('MCU synchronized time (s)');
exportgraphics(f1,fullfile(outDir,'Frozen_TCN_measured_vs_predicted.png'),'Resolution',180);

f2 = figure('Name','Frozen TCN compensation residual');
plot(targetTime,rawNorm,'LineWidth',1.0); hold on;
plot(targetTime,aiNorm,'LineWidth',1.1);
grid on;
xlabel('MCU synchronized time (s)');
ylabel('Cartesian error norm (mm)');
title('New-run frozen TCN shadow compensation');
legend('No compensation','Predicted residual after frozen TCN compensation','Location','best');
exportgraphics(f2,fullfile(outDir,'Frozen_TCN_residual.png'),'Resolution',180);

labels = {'No compensation','Frozen TCN'};
vals = [meanRaw meanAI];
if lutAvailable
    labels = {'No compensation','Per-step LUT','Frozen TCN'};
    vals = [meanRaw meanLUT meanAI];
end

f3 = figure('Name','New-run compensation comparison');
bar(vals);
grid on;
set(gca,'XTick',1:numel(labels),'XTickLabel',labels);
ylabel('Mean Cartesian residual norm (mm)');
title('NEW RUN: frozen-model compensation comparison');
exportgraphics(f3,fullfile(outDir,'Frozen_TCN_comparison.png'),'Resolution',180);

save('AI_Frozen_Shadow_Validation.mat','Shadow','-v7.3');

fprintf('Saved: AI_Frozen_Shadow_Validation.mat\n');
fprintf('Plots: %s\n',outDir);
end
