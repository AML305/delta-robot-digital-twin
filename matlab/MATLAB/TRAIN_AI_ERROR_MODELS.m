function TRAIN_AI_ERROR_MODELS()
% ================================================================
% TRAIN_AI_ERROR_MODELS
%
% DELTA ROBOT - MACHINE LEARNING FROM CSV FILES
%
% Input data:
%   SIMULINK\AI_CSV_Data\Valid\Cycle_*.csv
%
% Machine Learning models:
%   1. Linear Regression
%   2. Regression Tree
%   3. Bagged Trees Ensemble
%
% The AI learns directly from the valid CSV files.
%
% INPUT FEATURES:
%   cycle_time_s
%   move_id
%   move_time_s
%   q1_cmd_rad
%   q2_cmd_rad
%   q3_cmd_rad
%   x_cmd_mm
%   y_cmd_mm
%   z_cmd_mm
%
% TARGET:
%   e_q1_rad
%   e_q2_rad
%   e_q3_rad
%
% Note:
% q_actual is NOT used as an INPUT because:
%
%   e_q = q_cmd - q_actual
%
% If q_actual were an input, the AI would almost directly see the answer.
%
% ================================================================

clc;
close all;

rng(42);


%% ================================================================
% PROJECT PATH
% ================================================================

matlabDir = fileparts(mfilename('fullpath'));

projectRoot = fileparts(matlabDir);

dataDir = fullfile( ...
    projectRoot, ...
    'SIMULINK', ...
    'AI_CSV_Data', ...
    'Valid');
% Release layout: prefer <repo>/data/real_robot/valid when it exists.
releaseDir = fullfile(fileparts(projectRoot),'data','real_robot','valid');
if isfolder(releaseDir), dataDir = releaseDir; end


assert(isfolder(dataDir), ...
    'Folder not found:\n%s', dataDir);


%% ================================================================
% FIND CSV FILES
% ================================================================

files = dir(fullfile( ...
    dataDir, ...
    'Cycle_*.csv'));


assert(~isempty(files), ...
    'No Cycle_*.csv file found in the Valid folder.');


fprintf('\n');
fprintf('============================================================\n');
fprintf(' DELTA ROBOT - MACHINE LEARNING FROM CSV\n');
fprintf('============================================================\n');

fprintf('CSV folder : %s\n', dataDir);
fprintf('CSV files  : %d\n', numel(files));

fprintf('============================================================\n\n');


%% ================================================================
% REQUIRED COLUMNS
% ================================================================

featureNames = { ...
    'cycle_time_s', ...
    'move_id', ...
    'move_time_s', ...
    'q1_cmd_rad', ...
    'q2_cmd_rad', ...
    'q3_cmd_rad', ...
    'x_cmd_mm', ...
    'y_cmd_mm', ...
    'z_cmd_mm'};


targetNames = { ...
    'e_q1_rad', ...
    'e_q2_rad', ...
    'e_q3_rad'};


requiredNames = [ ...
    featureNames, ...
    targetNames];


%% ================================================================
% READ ALL CSV FILES
% ================================================================

DataByFile = cell(numel(files),1);

validFile = false(numel(files),1);

totalSamples = 0;


for k = 1:numel(files)

    filePath = fullfile( ...
        files(k).folder, ...
        files(k).name);


    fprintf( ...
        'Reading %2d/%2d : %s\n', ...
        k, ...
        numel(files), ...
        files(k).name);


    try

        T = readtable(filePath);


        %% --------------------------------------------------------
        % Check required variables
        % ---------------------------------------------------------

        vars = T.Properties.VariableNames;


        missingVars = setdiff( ...
            requiredNames, ...
            vars);


        if ~isempty(missingVars)

            fprintf( ...
                2, ...
                '  REJECT FILE - missing columns:\n');

            disp(missingVars);

            continue;

        end


        %% --------------------------------------------------------
        % Keep only required columns
        % ---------------------------------------------------------

        T = T(:, requiredNames);


        %% --------------------------------------------------------
        % Remove NaN / Inf
        % ---------------------------------------------------------

        A = T{:,:};


        goodRows = ...
            all(isfinite(A),2);


        badCount = ...
            sum(~goodRows);


        if badCount > 0

            fprintf( ...
                '  Removed bad rows : %d\n', ...
                badCount);


            T = T(goodRows,:);

        end


        if height(T) < 100

            fprintf( ...
                2, ...
                '  REJECT FILE - too few samples (%d)\n', ...
                height(T));

            continue;

        end


        DataByFile{k} = T;

        validFile(k) = true;

        totalSamples = ...
            totalSamples + height(T);


    catch ME

        fprintf( ...
            2, ...
            '  ERROR reading file: %s\n', ...
            ME.message);

    end

end


%% ================================================================
% REMOVE INVALID FILES
% ================================================================

files = files(validFile);

DataByFile = DataByFile(validFile);


nFiles = numel(files);


assert(nFiles >= 5, ...
    'At least 5 valid CSV files are needed for the Train/Val/Test split.');


fprintf('\n');
fprintf('Valid CSV files : %d\n', nFiles);
fprintf('Total samples   : %d\n', totalSamples);


%% ================================================================
% SPLIT BY CSV FILE
%
% IMPORTANT:
% Do not split randomly by row.
%
% Each file/cycle must lie entirely within one of:
%   Train
%   Validation
%   Test
% ================================================================

order = randperm(nFiles);


nTrain = floor(0.70*nFiles);

nVal = floor(0.15*nFiles);


if nVal < 1
    nVal = 1;
end


nTest = ...
    nFiles - ...
    nTrain - ...
    nVal;


if nTest < 1

    nTest = 1;

    nTrain = ...
        nFiles - ...
        nVal - ...
        nTest;

end


trainIdx = ...
    order(1:nTrain);


valIdx = ...
    order( ...
        nTrain+1 : ...
        nTrain+nVal);


testIdx = ...
    order( ...
        nTrain+nVal+1 : end);


fprintf('\n');
fprintf('================ DATA SPLIT =================\n');

fprintf( ...
    'Train CSV : %d\n', ...
    numel(trainIdx));

fprintf( ...
    'Val CSV   : %d\n', ...
    numel(valIdx));

fprintf( ...
    'Test CSV  : %d\n', ...
    numel(testIdx));

fprintf('=============================================\n');


%% ================================================================
% MERGE FILES INSIDE EACH DATASET
% ================================================================

TrainTable = vertcat( ...
    DataByFile{trainIdx});


ValTable = vertcat( ...
    DataByFile{valIdx});


TestTable = vertcat( ...
    DataByFile{testIdx});


fprintf('\n');

fprintf( ...
    'Train samples : %d\n', ...
    height(TrainTable));

fprintf( ...
    'Val samples   : %d\n', ...
    height(ValTable));

fprintf( ...
    'Test samples  : %d\n', ...
    height(TestTable));


%% ================================================================
% BUILD X / Y
% ================================================================

XTrain = ...
    TrainTable{:,featureNames};


YTrain = ...
    TrainTable{:,targetNames};


XVal = ...
    ValTable{:,featureNames};


YVal = ...
    ValTable{:,targetNames};


XTest = ...
    TestTable{:,featureNames};


YTest = ...
    TestTable{:,targetNames};


%% ================================================================
% NORMALIZATION
%
% Mean / std are computed from TRAIN data ONLY.
% ================================================================

muX = ...
    mean(XTrain,1);


sigmaX = ...
    std(XTrain,0,1);


sigmaX( ...
    sigmaX < 1e-12) = 1;


XTrainN = ...
    (XTrain-muX) ./ sigmaX;


XValN = ...
    (XVal-muX) ./ sigmaX;


XTestN = ...
    (XTest-muX) ./ sigmaX;


%% ================================================================
% MODEL DEFINITIONS
% ================================================================

modelNames = { ...
    'Linear Regression', ...
    'Regression Tree', ...
    'Bagged Trees'};


nModels = ...
    numel(modelNames);


nTargets = ...
    numel(targetNames);


Models = ...
    cell(nModels,nTargets);


ValRMSE = ...
    zeros(nModels,nTargets);


ValMAE = ...
    zeros(nModels,nTargets);


ValR2 = ...
    zeros(nModels,nTargets);


TestRMSE = ...
    zeros(nModels,nTargets);


TestMAE = ...
    zeros(nModels,nTargets);


TestR2 = ...
    zeros(nModels,nTargets);


%% ================================================================
% TRAIN MODELS
% ================================================================

for j = 1:nTargets

    fprintf('\n');
    fprintf('============================================================\n');

    fprintf( ...
        ' TARGET : %s\n', ...
        targetNames{j});

    fprintf('============================================================\n');


    yTrain = ...
        YTrain(:,j);


    yVal = ...
        YVal(:,j);


    yTest = ...
        YTest(:,j);


    %% ------------------------------------------------------------
    % 1. LINEAR REGRESSION
    % ------------------------------------------------------------

    fprintf('Training Linear Regression...\n');


    mdlLinear = fitrlinear( ...
        XTrainN, ...
        yTrain, ...
        'Learner', ...
        'leastsquares', ...
        'Regularization', ...
        'ridge', ...
        'Lambda', ...
        1e-5);


    Models{1,j} = ...
        mdlLinear;


    %% ------------------------------------------------------------
    % 2. REGRESSION TREE
    % ------------------------------------------------------------

    fprintf('Training Regression Tree...\n');


    mdlTree = fitrtree( ...
        XTrainN, ...
        yTrain, ...
        'MinLeafSize', ...
        20);


    Models{2,j} = ...
        mdlTree;


    %% ------------------------------------------------------------
    % 3. BAGGED TREE ENSEMBLE
    % ------------------------------------------------------------

    fprintf('Training Bagged Trees...\n');


    treeTemplate = templateTree( ...
        'MinLeafSize', ...
        10);


    mdlBag = fitrensemble( ...
        XTrainN, ...
        yTrain, ...
        'Method', ...
        'Bag', ...
        'NumLearningCycles', ...
        100, ...
        'Learners', ...
        treeTemplate);


    Models{3,j} = ...
        mdlBag;


    %% ============================================================
    % VALIDATION
    % ============================================================

    for m = 1:nModels

        yPredVal = predict( ...
            Models{m,j}, ...
            XValN);


        errVal = ...
            yVal - yPredVal;


        ValRMSE(m,j) = ...
            sqrt(mean(errVal.^2));


        ValMAE(m,j) = ...
            mean(abs(errVal));


        ssRes = ...
            sum(errVal.^2);


        ssTot = ...
            sum((yVal-mean(yVal)).^2);


        if ssTot > eps

            ValR2(m,j) = ...
                1 - ssRes/ssTot;

        else

            ValR2(m,j) = NaN;

        end


        %% --------------------------------------------------------
        % TEST
        % ---------------------------------------------------------

        yPredTest = predict( ...
            Models{m,j}, ...
            XTestN);


        errTest = ...
            yTest - yPredTest;


        TestRMSE(m,j) = ...
            sqrt(mean(errTest.^2));


        TestMAE(m,j) = ...
            mean(abs(errTest));


        ssRes = ...
            sum(errTest.^2);


        ssTot = ...
            sum((yTest-mean(yTest)).^2);


        if ssTot > eps

            TestR2(m,j) = ...
                1 - ssRes/ssTot;

        else

            TestR2(m,j) = NaN;

        end

    end

end


%% ================================================================
% SHOW VALIDATION RESULTS
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' VALIDATION RESULTS\n');
fprintf('============================================================\n');


for j = 1:nTargets

    fprintf('\n');

    fprintf( ...
        'Target: %s\n', ...
        targetNames{j});


    fprintf( ...
        '%-20s %-14s %-14s %-12s\n', ...
        'Model', ...
        'RMSE(rad)', ...
        'MAE(rad)', ...
        'R2');


    for m = 1:nModels

        fprintf( ...
            '%-20s %-14.6e %-14.6e %-12.5f\n', ...
            modelNames{m}, ...
            ValRMSE(m,j), ...
            ValMAE(m,j), ...
            ValR2(m,j));

    end

end


%% ================================================================
% SELECT BEST MODEL FROM VALIDATION
% ================================================================

BestModels = ...
    cell(1,nTargets);


bestModelIndex = ...
    zeros(1,nTargets);


for j = 1:nTargets

    [~,idx] = ...
        min(ValRMSE(:,j));


    bestModelIndex(j) = ...
        idx;


    BestModels{j} = ...
        Models{idx,j};

end


%% ================================================================
% SHOW TEST RESULTS
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' TEST RESULTS\n');
fprintf('============================================================\n');


for j = 1:nTargets

    fprintf('\n');

    fprintf( ...
        'Target: %s\n', ...
        targetNames{j});


    fprintf( ...
        '%-20s %-14s %-14s %-12s\n', ...
        'Model', ...
        'RMSE(rad)', ...
        'MAE(rad)', ...
        'R2');


    for m = 1:nModels

        fprintf( ...
            '%-20s %-14.6e %-14.6e %-12.5f\n', ...
            modelNames{m}, ...
            TestRMSE(m,j), ...
            TestMAE(m,j), ...
            TestR2(m,j));

    end

end


%% ================================================================
% BEST MODEL SUMMARY
% ================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' BEST MACHINE LEARNING MODEL\n');
fprintf('============================================================\n');


for j = 1:nTargets

    m = ...
        bestModelIndex(j);


    fprintf('\n');

    fprintf( ...
        '%s\n', ...
        targetNames{j});


    fprintf( ...
        'Best model      : %s\n', ...
        modelNames{m});


    fprintf( ...
        'Validation RMSE : %.6e rad\n', ...
        ValRMSE(m,j));


    fprintf( ...
        'Test RMSE       : %.6e rad\n', ...
        TestRMSE(m,j));


    fprintf( ...
        'Test MAE        : %.6e rad\n', ...
        TestMAE(m,j));


    fprintf( ...
        'Test R2         : %.6f\n', ...
        TestR2(m,j));

end


%% ================================================================
% PREDICT TEST DATA USING BEST MODELS
% ================================================================

YTestPred = ...
    zeros(size(YTest));


for j = 1:nTargets

    YTestPred(:,j) = ...
        predict( ...
            BestModels{j}, ...
            XTestN);

end


%% ================================================================
% GLOBAL METRICS
% ================================================================

residual = ...
    YTest - YTestPred;


overallRMSE = ...
    sqrt(mean(residual(:).^2));


overallMAE = ...
    mean(abs(residual(:)));


fprintf('\n');
fprintf('============================================================\n');
fprintf(' OVERALL TEST PERFORMANCE\n');
fprintf('============================================================\n');

fprintf( ...
    'Overall RMSE : %.6e rad\n', ...
    overallRMSE);


fprintf( ...
    'Overall MAE  : %.6e rad\n', ...
    overallMAE);

fprintf('============================================================\n');


%% ================================================================
% SAVE TRAINED AI MODELS
% ================================================================

modelFile = fullfile( ...
    dataDir, ...
    'AI_ERROR_MODELS_FROM_CSV.mat');


trainFiles = ...
    {files(trainIdx).name};


valFiles = ...
    {files(valIdx).name};


testFiles = ...
    {files(testIdx).name};


save( ...
    modelFile, ...
    'BestModels', ...
    'Models', ...
    'modelNames', ...
    'bestModelIndex', ...
    'featureNames', ...
    'targetNames', ...
    'muX', ...
    'sigmaX', ...
    'ValRMSE', ...
    'ValMAE', ...
    'ValR2', ...
    'TestRMSE', ...
    'TestMAE', ...
    'TestR2', ...
    'YTest', ...
    'YTestPred', ...
    'trainFiles', ...
    'valFiles', ...
    'testFiles');


fprintf('\n');
fprintf('Trained AI models saved:\n');
fprintf('%s\n', modelFile);


%% ================================================================
% SAVE TEST PREDICTIONS TO CSV
% ================================================================

PredictionTable = table( ...
    YTest(:,1), ...
    YTestPred(:,1), ...
    YTest(:,2), ...
    YTestPred(:,2), ...
    YTest(:,3), ...
    YTestPred(:,3), ...
    'VariableNames', { ...
        'e_q1_actual', ...
        'e_q1_predicted', ...
        'e_q2_actual', ...
        'e_q2_predicted', ...
        'e_q3_actual', ...
        'e_q3_predicted'});


predictionFile = fullfile( ...
    dataDir, ...
    'AI_TEST_PREDICTIONS.csv');


writetable( ...
    PredictionTable, ...
    predictionFile);


fprintf('\n');
fprintf('Test predictions saved:\n');
fprintf('%s\n', predictionFile);


%% ================================================================
% PLOT JOINT 1
% ================================================================

figure( ...
    'Name', ...
    'Joint 1 AI Prediction');


plot( ...
    YTest(:,1), ...
    'LineWidth', ...
    1);


hold on;


plot( ...
    YTestPred(:,1), ...
    'LineWidth', ...
    1);


grid on;


xlabel('Test sample');

ylabel('e_{q1} (rad)');


title( ...
    'Joint 1 Error - Actual vs Machine Learning Prediction');


legend( ...
    'Actual', ...
    'ML Prediction');


%% ================================================================
% PLOT JOINT 2
% ================================================================

figure( ...
    'Name', ...
    'Joint 2 AI Prediction');


plot( ...
    YTest(:,2), ...
    'LineWidth', ...
    1);


hold on;


plot( ...
    YTestPred(:,2), ...
    'LineWidth', ...
    1);


grid on;


xlabel('Test sample');

ylabel('e_{q2} (rad)');


title( ...
    'Joint 2 Error - Actual vs Machine Learning Prediction');


legend( ...
    'Actual', ...
    'ML Prediction');


%% ================================================================
% PLOT JOINT 3
% ================================================================

figure( ...
    'Name', ...
    'Joint 3 AI Prediction');


plot( ...
    YTest(:,3), ...
    'LineWidth', ...
    1);


hold on;


plot( ...
    YTestPred(:,3), ...
    'LineWidth', ...
    1);


grid on;


xlabel('Test sample');

ylabel('e_{q3} (rad)');


title( ...
    'Joint 3 Error - Actual vs Machine Learning Prediction');


legend( ...
    'Actual', ...
    'ML Prediction');


fprintf('\n');
fprintf('============================================================\n');
fprintf(' MACHINE LEARNING TRAINING COMPLETE\n');
fprintf('============================================================\n');

end