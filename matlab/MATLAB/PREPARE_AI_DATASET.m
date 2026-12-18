%% PREPARE_AI_DATASET.m
clc
clear

rootDir = fullfile( ...
    fileparts(fileparts(mfilename('fullpath'))), ...
    'SIMULINK', ...
    'AI_CSV_Data', ...
    'Valid');
% Release layout: prefer <repo>/data/real_robot/valid when it exists.
releaseDir = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'data','real_robot','valid');
if isfolder(releaseDir), rootDir = releaseDir; end

files = dir(fullfile(rootDir,'Cycle_*.csv'));

assert(~isempty(files), ...
    'No CSV found in AI_CSV_Data\Valid');

fprintf('Valid CSV files: %d\n',numel(files));

ALL = table;

for k = 1:numel(files)

    filePath = fullfile(files(k).folder,files(k).name);

    T = readtable(filePath);

    % Enforce the 20-column schema
    assert(width(T)==20, ...
        'File %s does not have 20 columns.',files(k).name);

    % Remove NaN / Inf rows if present
    numericData = T{:,:};

    good = all(isfinite(numericData),2);

    if any(~good)
        fprintf('Warning: %s removed %d bad rows\n', ...
            files(k).name,sum(~good));

        T = T(good,:);
    end

    ALL = [ALL; T]; %#ok<AGROW>
end


%% ============================================================
% DATASET CHECK
% ============================================================

cycles = unique(ALL.cycle_id);

fprintf('\n========== DATASET SUMMARY ==========\n');
fprintf('Cycles          : %d\n',numel(cycles));
fprintf('Total samples   : %d\n',height(ALL));
fprintf('Columns         : %d\n',width(ALL));

dt = diff(ALL.t_sync_s);

fprintf('NaN/Inf         : %d\n', ...
    sum(~all(isfinite(ALL{:,:}),2)));

fprintf('Cycle ID range  : %d -> %d\n', ...
    min(cycles),max(cycles));

fprintf('=====================================\n');


%% ============================================================
% SELECT AI INPUT / TARGET
%
% Do NOT use q_actual to predict e_q
% because:
% e_q = q_cmd - q_actual
%
% Using q_actual as input would cause target leakage.
% ============================================================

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


X = ALL{:,featureNames};

Y = ALL{:,targetNames};


%% ============================================================
% SPLIT BY CYCLE
%
% Do not split randomly by row.
% A row split would put the same trajectory in both train and test.
% ============================================================

rng(42);

cycles = unique(ALL.cycle_id);
cycles = cycles(randperm(numel(cycles)));

Nc = numel(cycles);

nTrain = floor(0.70*Nc);
nVal   = floor(0.15*Nc);

trainCycles = cycles(1:nTrain);

valCycles = cycles( ...
    nTrain+1 : nTrain+nVal);

testCycles = cycles( ...
    nTrain+nVal+1 : end);


idxTrain = ismember(ALL.cycle_id,trainCycles);
idxVal   = ismember(ALL.cycle_id,valCycles);
idxTest  = ismember(ALL.cycle_id,testCycles);


XTrain = X(idxTrain,:);
YTrain = Y(idxTrain,:);

XVal = X(idxVal,:);
YVal = Y(idxVal,:);

XTest = X(idxTest,:);
YTest = Y(idxTest,:);


%% ============================================================
% NORMALIZATION
% Take mean/std from the TRAIN SET only
% ============================================================

muX = mean(XTrain,1);
sigmaX = std(XTrain,0,1);

sigmaX(sigmaX < 1e-12) = 1;


XTrainN = (XTrain-muX)./sigmaX;
XValN   = (XVal-muX)./sigmaX;
XTestN  = (XTest-muX)./sigmaX;


%% ============================================================
% SAVE
% ============================================================

saveFile = fullfile(rootDir,'AI_DATASET_PREPARED.mat');

save(saveFile, ...
    'ALL', ...
    'featureNames', ...
    'targetNames', ...
    'XTrain','YTrain', ...
    'XVal','YVal', ...
    'XTest','YTest', ...
    'XTrainN','XValN','XTestN', ...
    'muX','sigmaX', ...
    'trainCycles','valCycles','testCycles');


fprintf('\n========== SPLIT ==========\n');
fprintf('Train cycles : %d | samples = %d\n', ...
    numel(trainCycles),size(XTrain,1));

fprintf('Val cycles   : %d | samples = %d\n', ...
    numel(valCycles),size(XVal,1));

fprintf('Test cycles  : %d | samples = %d\n', ...
    numel(testCycles),size(XTest,1));

fprintf('\nSaved:\n%s\n',saveFile);
fprintf('===========================\n');