function Dataset = AI_01_prepare_dataset(AI_Stream_Log)
% AI_01_prepare_dataset
% Robot Delta - build sequence dataset from synchronized continuous stream.
%
% IMPORTANT DESIGN:
% - Encoder/actual data are used to CREATE the true error labels.
% - Main deployable AI features are command-side/time/direction features so
%   the trained model can later be used in simulate-before-execute.
% - Train/validation/test are split by whole Move IDs, never random samples.
%
% AI_Stream_Log columns (47):
%  1      t_sync_s
%  2:4    q_cmd_rad
%  5:7    q_actual_rad
%  8:10   xyz_cmd_mm
% 11:13   xyz_actual_mm
% 14:16   e_q_rad
% 17:19   e_xyz_mm
% 20      e_q_norm_rad
% 21      e_xyz_norm_mm
% 22:24   running_rmse_q_rad
% 25:27   running_rmse_xyz_mm
% 28:30   running_max_abs_q_rad
% 31:33   running_max_abs_xyz_mm
% 34      running_sample_count
% 35      trajectory_index
% 36      trajectory_time_s
% 37      trajectory_state
% 38      cycle_active
% 39      cycle_state
% 40      motion_active
% 41      move_id
% 42      move_done_id
% 43      move_step_id
% 44      move_start_us
% 45      move_finish_us
% 46      robot_state
% 47      sync_dt_us
%
% Output feature sequence X(t-window:t):
%  q_cmd(3), xyz_cmd(3), dq_cmd(3), dxyz_cmd(3),
%  trajectory_time_s(1), move_direction_xyz(3),
%  move_start_xyz(3), move_target_xyz(3) = 22 features.
%
% Target Y = true future Cartesian tracking error e_xyz(t + horizon),
% obtained from encoder-derived xyz_actual.

if nargin < 1
    if evalin('base','exist(''AI_Stream_Log'',''var'')') ~= 1
        error(['AI_Stream_Log is not available in the base workspace. ' ...
               'Run the AI_COMPLETE Simulink model first.']);
    end
    AI_Stream_Log = evalin('base','AI_Stream_Log');
end

%% USER-TUNABLE TRAINING DATA SETTINGS (do not affect robot control)
WINDOW_SECONDS  = 0.20;   % command history seen by the model
HORIZON_SECONDS = 0.05;   % predict error this far ahead
STRIDE_SECONDS  = 0.02;   % spacing between generated training windows
TRAIN_RATIO = 0.70;
VAL_RATIO   = 0.15;
% remaining fraction = test

%% Normalize To Workspace shape to N x 47
A = double(AI_Stream_Log);
sz = size(A);

if ndims(A) == 3 && sz(1) == 1 && sz(2) == 47
    A = reshape(permute(A,[3 2 1]),sz(3),47);
elseif ismatrix(A) && size(A,2) == 47
    % already N x 47
elseif ismatrix(A) && size(A,1) == 47
    A = A.';
else
    error('Unexpected AI_Stream_Log size: %s. Expected 1x47xN or Nx47.',mat2str(sz));
end

% Basic sample validity.
finiteCore = all(isfinite(A(:,1:21)),2);
valid = finiteCore & A(:,41) > 0 & A(:,40) == 1;
A = A(valid,:);

assert(size(A,1) >= 50,'Too few valid motion samples in AI_Stream_Log.');

% Sort by synchronized MCU time while preserving monotonic stream.
[~,ord] = sort(A(:,1),'ascend');
A = A(ord,:);

%% Estimate actual sample period from within-Move samples
moveId = A(:,41);
dt = diff(A(:,1));
sameMove = diff(moveId) == 0;
dtGood = dt(sameMove & dt > 0 & isfinite(dt));
assert(~isempty(dtGood),'Could not estimate synchronized sample period.');
medianDt = median(dtGood);

windowLen  = max(5,round(WINDOW_SECONDS/medianDt));
horizonLen = max(1,round(HORIZON_SECONDS/medianDt));
strideLen  = max(1,round(STRIDE_SECONDS/medianDt));

fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - AI SEQUENCE DATASET PREPARATION\n');
fprintf('============================================================\n');
fprintf('Valid continuous samples : %d\n',size(A,1));
fprintf('Median sample period      : %.6f s (%.2f Hz)\n',medianDt,1/medianDt);
fprintf('Window                    : %d samples (%.3f s)\n',windowLen,windowLen*medianDt);
fprintf('Prediction horizon        : %d samples (%.3f s)\n',horizonLen,horizonLen*medianDt);
fprintf('Window stride             : %d samples (%.3f s)\n',strideLen,strideLen*medianDt);

%% Feature definition
featureNames = { ...
    'q1_cmd','q2_cmd','q3_cmd', ...
    'x_cmd','y_cmd','z_cmd', ...
    'dq1_cmd','dq2_cmd','dq3_cmd', ...
    'dx_cmd','dy_cmd','dz_cmd', ...
    'trajectory_time_s', ...
    'move_dir_x','move_dir_y','move_dir_z', ...
    'move_start_x','move_start_y','move_start_z', ...
    'move_target_x','move_target_y','move_target_z'};

X = cell(0,1);
Y = zeros(0,3);
sampleMoveId = zeros(0,1);
sampleStepId = zeros(0,1);
sampleTargetTime = zeros(0,1);
XLast = zeros(0,numel(featureNames));

uniqueMoves = unique(moveId,'stable');
moveUsable = false(size(uniqueMoves));

for m = 1:numel(uniqueMoves)
    mid = uniqueMoves(m);
    idx = find(moveId == mid);
    M = A(idx,:);

    if size(M,1) < (windowLen + horizonLen + 1)
        continue;
    end

    t = M(:,1);
    qCmd = M(:,2:4);
    xyzCmd = M(:,8:10);
    eXYZ = M(:,17:19);

    % Derivatives from the command stream only.
    dqCmd = zeros(size(qCmd));
    dxyzCmd = zeros(size(xyzCmd));
    dtm = diff(t);
    good = dtm > 0 & isfinite(dtm);
    for k = 2:size(M,1)
        dtk = t(k)-t(k-1);
        if dtk > 0 && isfinite(dtk)
            dqCmd(k,:) = (qCmd(k,:)-qCmd(k-1,:))/dtk;
            dxyzCmd(k,:) = (xyzCmd(k,:)-xyzCmd(k-1,:))/dtk;
        else
            dqCmd(k,:) = dqCmd(k-1,:);
            dxyzCmd(k,:) = dxyzCmd(k-1,:);
        end
    end
    if size(M,1) >= 2
        dqCmd(1,:) = dqCmd(2,:);
        dxyzCmd(1,:) = dxyzCmd(2,:);
    end

    startXYZ = xyzCmd(1,:);
    targetXYZ = xyzCmd(end,:);
    moveDir = targetXYZ - startXYZ;

    F = [ ...
        qCmd, ...                         % 3
        xyzCmd, ...                       % 3
        dqCmd, ...                        % 3
        dxyzCmd, ...                      % 3
        M(:,36), ...                      % trajectory time
        repmat(moveDir,size(M,1),1), ...  % direction
        repmat(startXYZ,size(M,1),1), ... % start point
        repmat(targetXYZ,size(M,1),1)];   % target point

    assert(size(F,2) == numel(featureNames));

    lastStart = size(M,1) - windowLen - horizonLen + 1;
    generated = 0;
    for s = 1:strideLen:lastStart
        e = s + windowLen - 1;
        targetIdx = e + horizonLen;
        seq = F(s:e,:).'; % features x time

        if all(isfinite(seq(:))) && all(isfinite(eXYZ(targetIdx,:)))
            X{end+1,1} = seq; %#ok<AGROW>
            XLast(end+1,:) = F(e,:); %#ok<AGROW>
            Y(end+1,:) = eXYZ(targetIdx,:); %#ok<AGROW>
            sampleMoveId(end+1,1) = mid; %#ok<AGROW>
            sampleStepId(end+1,1) = M(targetIdx,43); %#ok<AGROW>
            sampleTargetTime(end+1,1) = M(targetIdx,1); %#ok<AGROW>
            generated = generated + 1;
        end
    end
    moveUsable(m) = generated > 0;
end

assert(~isempty(X),'No AI training windows were generated.');

%% Split by WHOLE Move IDs, chronological
usedMoves = unique(sampleMoveId,'stable');
nMoves = numel(usedMoves);
assert(nMoves >= 6,'Need at least 6 usable Moves for train/validation/test split.');

nTrainMoves = max(1,floor(TRAIN_RATIO*nMoves));
nValMoves = max(1,floor(VAL_RATIO*nMoves));
if nTrainMoves + nValMoves >= nMoves
    nValMoves = 1;
    nTrainMoves = nMoves - 2;
end

trainMoves = usedMoves(1:nTrainMoves);
valMoves   = usedMoves(nTrainMoves+1:nTrainMoves+nValMoves);
testMoves  = usedMoves(nTrainMoves+nValMoves+1:end);

isTrain = ismember(sampleMoveId,trainMoves);
isVal   = ismember(sampleMoveId,valMoves);
isTest  = ismember(sampleMoveId,testMoves);

Dataset = struct();
Dataset.XTrain = X(isTrain);
Dataset.YTrain = Y(isTrain,:);
Dataset.XTrainLast = XLast(isTrain,:);
Dataset.MoveTrain = sampleMoveId(isTrain);
Dataset.StepTrain = sampleStepId(isTrain);

Dataset.XVal = X(isVal);
Dataset.YVal = Y(isVal,:);
Dataset.XValLast = XLast(isVal,:);
Dataset.MoveVal = sampleMoveId(isVal);
Dataset.StepVal = sampleStepId(isVal);

Dataset.XTest = X(isTest);
Dataset.YTest = Y(isTest,:);
Dataset.XTestLast = XLast(isTest,:);
Dataset.MoveTest = sampleMoveId(isTest);
Dataset.StepTest = sampleStepId(isTest);
Dataset.TargetTimeTest = sampleTargetTime(isTest);

Dataset.featureNames = featureNames;
Dataset.windowLen = windowLen;
Dataset.horizonLen = horizonLen;
Dataset.strideLen = strideLen;
Dataset.medianDt = medianDt;
Dataset.windowSecondsActual = windowLen*medianDt;
Dataset.horizonSecondsActual = horizonLen*medianDt;
Dataset.columnCountRaw = 47;
Dataset.trainMoves = trainMoves;
Dataset.valMoves = valMoves;
Dataset.testMoves = testMoves;

fprintf('Generated windows          : %d\n',numel(X));
fprintf('Usable Move IDs            : %d\n',nMoves);
fprintf('Train Moves / windows      : %d / %d\n',numel(trainMoves),nnz(isTrain));
fprintf('Validation Moves / windows : %d / %d\n',numel(valMoves),nnz(isVal));
fprintf('Test Moves / windows       : %d / %d\n',numel(testMoves),nnz(isTest));
fprintf('Feature count              : %d\n',numel(featureNames));

save('AI_Sequence_Dataset.mat','Dataset','-v7.3');
fprintf('Saved: AI_Sequence_Dataset.mat\n');
fprintf('============================================================\n');
end
