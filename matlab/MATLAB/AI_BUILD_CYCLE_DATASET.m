function Dataset = AI_BUILD_CYCLE_DATASET()
% Build the cumulative TCN dataset from authoritative completed Cycle files.
% Split is by WHOLE CYCLE, never by random neighboring samples.

cfg = AI_CONTINUOUS_CONFIG();
files = dir(fullfile(cfg.archiveDir,'Cycle_*.mat'));
assert(~isempty(files),'No Cycle archive files found.');

[~,ord] = sort({files.name});
files = files(ord);

cycleRows = {};
cycleIds = [];
allDt = [];

for k = 1:numel(files)
    S = load(fullfile(files(k).folder,files(k).name),'Cycle');
    C = S.Cycle;

    if ~C.validForTraining
        continue;
    end

    A = double(C.data);
    if size(A,2) ~= 47
        continue;
    end

    A = A(all(isfinite(A(:,1:21)),2),:);
    if isempty(A)
        continue;
    end

    [~,ix] = sort(A(:,1));
    A = A(ix,:);

    dt = diff(A(:,1));
    sameMove = diff(A(:,41))==0;
    good = sameMove & dt>0 & isfinite(dt);
    allDt = [allDt; dt(good)]; %#ok<AGROW>

    cycleRows{end+1,1} = A; %#ok<AGROW>
    cycleIds(end+1,1) = double(C.cycleId); %#ok<AGROW>
end

assert(numel(cycleRows)>=3,'Need at least 3 valid completed cycles.');
assert(~isempty(allDt),'Could not estimate sample period.');

medianDt = median(allDt);
windowLen = max(5,round(cfg.windowSeconds/medianDt));
horizonLen = max(1,round(cfg.horizonSeconds/medianDt));
strideLen = max(1,round(cfg.strideSeconds/medianDt));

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
cycleOfWindow = zeros(0,1);
moveOfWindow = zeros(0,1);
stepOfWindow = zeros(0,1);
targetTime = zeros(0,1);
XLast = zeros(0,22);

for c = 1:numel(cycleRows)
    A = cycleRows{c};
    moves = unique(A(A(:,41)>0,41),'stable');

    for m = 1:numel(moves)
        mid = moves(m);
        R = A(A(:,41)==mid & A(:,40)==1,:);

        if size(R,1) < windowLen+horizonLen+1
            continue;
        end

        t = R(:,1);
        qCmd = R(:,2:4);
        xyzCmd = R(:,8:10);
        eXYZ = R(:,17:19);

        dq = zeros(size(qCmd));
        dx = zeros(size(xyzCmd));

        for j=2:size(R,1)
            d = t(j)-t(j-1);
            if d>0 && isfinite(d)
                dq(j,:) = (qCmd(j,:)-qCmd(j-1,:))/d;
                dx(j,:) = (xyzCmd(j,:)-xyzCmd(j-1,:))/d;
            else
                dq(j,:) = dq(j-1,:);
                dx(j,:) = dx(j-1,:);
            end
        end

        if size(R,1)>=2
            dq(1,:) = dq(2,:);
            dx(1,:) = dx(2,:);
        end

        startXYZ = xyzCmd(1,:);
        targetXYZ = xyzCmd(end,:);
        moveDir = targetXYZ-startXYZ;

        F = [qCmd xyzCmd dq dx R(:,36) ...
            repmat(moveDir,size(R,1),1) ...
            repmat(startXYZ,size(R,1),1) ...
            repmat(targetXYZ,size(R,1),1)];

        lastStart = size(R,1)-windowLen-horizonLen+1;

        for st=1:strideLen:lastStart
            en = st+windowLen-1;
            ti = en+horizonLen;
            seq = F(st:en,:).';

            if all(isfinite(seq(:))) && all(isfinite(eXYZ(ti,:)))
                X{end+1,1} = seq; %#ok<AGROW>
                Y(end+1,:) = eXYZ(ti,:); %#ok<AGROW>
                XLast(end+1,:) = F(en,:); %#ok<AGROW>
                cycleOfWindow(end+1,1) = c; %#ok<AGROW>
                moveOfWindow(end+1,1) = mid; %#ok<AGROW>
                stepOfWindow(end+1,1) = R(ti,43); %#ok<AGROW>
                targetTime(end+1,1) = R(ti,1); %#ok<AGROW>
            end
        end
    end
end

assert(~isempty(X),'No TCN windows generated.');

nCycles = numel(cycleRows);
nTrain = max(1,floor(0.70*nCycles));
nVal = max(1,floor(0.15*nCycles));
if nTrain+nVal>=nCycles
    nVal=1;
    nTrain=nCycles-2;
end

trainCycles = 1:nTrain;
valCycles = nTrain+(1:nVal);
testCycles = (nTrain+nVal+1):nCycles;

isTrain = ismember(cycleOfWindow,trainCycles);
isVal = ismember(cycleOfWindow,valCycles);
isTest = ismember(cycleOfWindow,testCycles);

assert(any(isTrain) && any(isVal) && any(isTest), ...
    'Whole-cycle split produced an empty partition.');

Dataset = struct();
Dataset.XTrain = X(isTrain);
Dataset.YTrain = Y(isTrain,:);
Dataset.XVal = X(isVal);
Dataset.YVal = Y(isVal,:);
Dataset.XTest = X(isTest);
Dataset.YTest = Y(isTest,:);
Dataset.XLastAll = XLast;
Dataset.XLastTest = XLast(isTest,:);
Dataset.CycleAll = cycleOfWindow;
Dataset.CycleTest = cycleOfWindow(isTest);
Dataset.MoveTest = moveOfWindow(isTest);
Dataset.StepTest = stepOfWindow(isTest);
Dataset.TargetTimeTest = targetTime(isTest);
Dataset.featureNames = featureNames;
Dataset.windowLen = windowLen;
Dataset.horizonLen = horizonLen;
Dataset.strideLen = strideLen;
Dataset.medianDt = medianDt;
Dataset.cycleIds = cycleIds;
Dataset.cycleCount = nCycles;
Dataset.windowCount = numel(X);

fprintf('\n============================================================\n');
fprintf('CONTINUOUS CYCLE TCN DATASET\n');
fprintf('============================================================\n');
fprintf('Completed cycles        : %d\n',nCycles);
fprintf('Windows                 : %d\n',numel(X));
fprintf('Median sample period    : %.6f s (%.2f Hz)\n',medianDt,1/medianDt);
fprintf('Window                  : %d samples (%.3f s)\n',windowLen,windowLen*medianDt);
fprintf('Prediction horizon      : %d samples (%.3f s)\n',horizonLen,horizonLen*medianDt);
fprintf('Train/Val/Test windows  : %d / %d / %d\n',nnz(isTrain),nnz(isVal),nnz(isTest));
fprintf('Feature count           : %d\n',numel(featureNames));
fprintf('Split                   : WHOLE CYCLE\n');
fprintf('============================================================\n');

end
