function Results = AI_02_train_models(Dataset)
% AI_02_train_models
% Train and compare:
%   1) TCN sequence regression (primary temporal model)
%   2) Gradient-Boosted Regression Ensemble (tabular baseline)
%   3) Existing per-step LUT (baseline only, if MAT file exists)
%
% Champion is selected using VALIDATION data, then reported on TEST data.

if nargin < 1
    if ~isfile('AI_Sequence_Dataset.mat')
        error('AI_Sequence_Dataset.mat not found. Run AI_01_prepare_dataset first.');
    end
    S = load('AI_Sequence_Dataset.mat','Dataset');
    Dataset = S.Dataset;
end

rng(42,'twister');

fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - AI ERROR MODEL TRAINING\n');
fprintf('============================================================\n');
fprintf('Prediction target: future e_xyz = xyz_cmd - xyz_actual\n');
fprintf('Train split: whole Move IDs only (no sample leakage)\n\n');

Results = struct();
Results.timestamp = datetime('now');
Results.featureNames = Dataset.featureNames;
Results.windowLen = Dataset.windowLen;
Results.horizonLen = Dataset.horizonLen;
Results.medianDt = Dataset.medianDt;

%% Common metric function
metric = @(Y,P) localMetrics(Y,P);

%% ---------------------------------------------------------
% Gradient Boosting baseline
%% ---------------------------------------------------------
Results.Ensemble.available = exist('fitrensemble','file') == 2;
if Results.Ensemble.available
    fprintf('Training Gradient Boosting baseline...\n');
    models = cell(1,3);
    predVal = zeros(size(Dataset.YVal));
    predTest = zeros(size(Dataset.YTest));
    for ax = 1:3
        models{ax} = fitrensemble( ...
            Dataset.XTrainLast,Dataset.YTrain(:,ax), ...
            'Method','LSBoost', ...
            'NumLearningCycles',200, ...
            'LearnRate',0.05);
        predVal(:,ax) = predict(models{ax},Dataset.XValLast);
        predTest(:,ax) = predict(models{ax},Dataset.XTestLast);
    end
    Results.Ensemble.models = models;
    Results.Ensemble.predVal = predVal;
    Results.Ensemble.predTest = predTest;
    Results.Ensemble.val = metric(Dataset.YVal,predVal);
    Results.Ensemble.test = metric(Dataset.YTest,predTest);
else
    warning('fitrensemble unavailable. Ensemble baseline skipped.');
end

%% ---------------------------------------------------------
% TCN sequence model
%% ---------------------------------------------------------
Results.TCN.available = exist('trainNetwork','file') == 2 && ...
                        exist('convolution1dLayer','file') == 2;
if Results.TCN.available
    fprintf('Training TCN sequence model...\n');
    nFeatures = numel(Dataset.featureNames);

    layers = [ ...
        sequenceInputLayer(nFeatures,'Normalization','zscore','Name','input')
        convolution1dLayer(3,64,'Padding','causal','DilationFactor',1,'Name','conv_d1')
        layerNormalizationLayer('Name','ln1')
        reluLayer('Name','relu1')
        dropoutLayer(0.10,'Name','drop1')
        convolution1dLayer(3,64,'Padding','causal','DilationFactor',2,'Name','conv_d2')
        layerNormalizationLayer('Name','ln2')
        reluLayer('Name','relu2')
        dropoutLayer(0.10,'Name','drop2')
        convolution1dLayer(3,64,'Padding','causal','DilationFactor',4,'Name','conv_d4')
        layerNormalizationLayer('Name','ln3')
        reluLayer('Name','relu3')
        globalAveragePooling1dLayer('Name','gap')
        fullyConnectedLayer(32,'Name','fc1')
        reluLayer('Name','relu4')
        fullyConnectedLayer(3,'Name','xyz_error')
        regressionLayer('Name','regression')];

    miniBatch = min(64,max(8,floor(numel(Dataset.XTrain)/10)));
    valFreq = max(1,floor(numel(Dataset.XTrain)/miniBatch));

    options = trainingOptions('adam', ...
        'MaxEpochs',80, ...
        'MiniBatchSize',miniBatch, ...
        'InitialLearnRate',1e-3, ...
        'GradientThreshold',5, ...
        'Shuffle','every-epoch', ...
        'ValidationData',{Dataset.XVal,Dataset.YVal}, ...
        'ValidationFrequency',valFreq, ...
        'Verbose',false, ...
        'Plots','none');

    [net,info] = trainNetwork(Dataset.XTrain,Dataset.YTrain,layers,options);
    predVal = predict(net,Dataset.XVal,'MiniBatchSize',miniBatch);
    predTest = predict(net,Dataset.XTest,'MiniBatchSize',miniBatch);

    Results.TCN.net = net;
    Results.TCN.info = info;
    Results.TCN.predVal = predVal;
    Results.TCN.predTest = predTest;
    Results.TCN.val = metric(Dataset.YVal,predVal);
    Results.TCN.test = metric(Dataset.YTest,predTest);
else
    warning('Deep Learning Toolbox / 1-D convolution unavailable. TCN skipped.');
end

%% ---------------------------------------------------------
% Existing LUT baseline on test data
%% ---------------------------------------------------------
Results.LUT.available = false;
if isfile('Cartesian_Compensation_Shadow.mat')
    L = load('Cartesian_Compensation_Shadow.mat');
    if isfield(L,'XYZ_COMP_LUT_SHADOW') && isfield(L,'XYZ_COMP_VALID_SHADOW')
        predLUT = zeros(size(Dataset.YTest));
        for i = 1:size(predLUT,1)
            sid = round(Dataset.StepTest(i));
            if sid >= 0 && sid <= 25 && logical(L.XYZ_COMP_VALID_SHADOW(sid+1))
                predLUT(i,:) = L.XYZ_COMP_LUT_SHADOW(sid+1,:);
            end
        end
        Results.LUT.available = true;
        Results.LUT.predTest = predLUT;
        Results.LUT.test = metric(Dataset.YTest,predLUT);
    end
end

%% ---------------------------------------------------------
% Select AI champion on VALIDATION residual, not TEST
%% ---------------------------------------------------------
names = strings(0,1);
vals = zeros(0,1);
if Results.Ensemble.available
    names(end+1) = "Ensemble";
    vals(end+1) = Results.Ensemble.val.meanResidualNorm;
end
if Results.TCN.available
    names(end+1) = "TCN";
    vals(end+1) = Results.TCN.val.meanResidualNorm;
end
assert(~isempty(names),'No trainable model is available.');
[~,best] = min(vals);
Results.champion = char(names(best));

if strcmp(Results.champion,'TCN')
    Results.championModel = Results.TCN.net;
    Results.championTest = Results.TCN.test;
    Results.championPredTest = Results.TCN.predTest;
else
    Results.championModel = Results.Ensemble.models;
    Results.championTest = Results.Ensemble.test;
    Results.championPredTest = Results.Ensemble.predTest;
end

%% Print compact comparison
fprintf('\nModel comparison (TEST set):\n');
fprintf('No compensation mean |e_xyz| : %.6f mm\n',mean(vecnorm(Dataset.YTest,2,2)));
if Results.LUT.available
    fprintf('LUT residual mean norm         : %.6f mm  (%.2f%% improvement)\n', ...
        Results.LUT.test.meanResidualNorm,Results.LUT.test.compImprovementPct);
end
if Results.Ensemble.available
    fprintf('Ensemble residual mean norm    : %.6f mm  (%.2f%% improvement)\n', ...
        Results.Ensemble.test.meanResidualNorm,Results.Ensemble.test.compImprovementPct);
end
if Results.TCN.available
    fprintf('TCN residual mean norm         : %.6f mm  (%.2f%% improvement)\n', ...
        Results.TCN.test.meanResidualNorm,Results.TCN.test.compImprovementPct);
end
fprintf('Champion selected on VALIDATION: %s\n',Results.champion);

save('AI_Training_Results.mat','Results','-v7.3');
AI_Error_Model = struct();
AI_Error_Model.modelType = Results.champion;
AI_Error_Model.model = Results.championModel;
AI_Error_Model.featureNames = Dataset.featureNames;
AI_Error_Model.windowLen = Dataset.windowLen;
AI_Error_Model.horizonLen = Dataset.horizonLen;
AI_Error_Model.medianDt = Dataset.medianDt;
AI_Error_Model.errorConvention = 'e_xyz = xyz_cmd - xyz_actual';
AI_Error_Model.compensationSign = 'xyz_corrected = xyz_desired + predicted_error';
AI_Error_Model.physicalEnable = false;
save('AI_Error_Model.mat','AI_Error_Model','-v7.3');

fprintf('Saved: AI_Training_Results.mat\n');
fprintf('Saved: AI_Error_Model.mat (physicalEnable=false)\n');
fprintf('============================================================\n');
end

function M = localMetrics(Y,P)
R = Y-P; % residual if P is applied as compensation
M.rmse = sqrt(mean((Y-P).^2,1));
M.mae = mean(abs(Y-P),1);
M.r2 = zeros(1,3);
for k=1:3
    den = sum((Y(:,k)-mean(Y(:,k))).^2);
    if den > 0
        M.r2(k) = 1 - sum((Y(:,k)-P(:,k)).^2)/den;
    else
        M.r2(k) = NaN;
    end
end
M.meanRawErrorNorm = mean(vecnorm(Y,2,2));
M.meanResidualNorm = mean(vecnorm(R,2,2));
M.compImprovementPct = 100*(M.meanRawErrorNorm-M.meanResidualNorm)/M.meanRawErrorNorm;
end
