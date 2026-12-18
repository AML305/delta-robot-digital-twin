function cfg = AI_CONTINUOUS_CONFIG()
% Central configuration for continuous cycle collection + periodic retraining.
%
% These values DO NOT command the robot and DO NOT enable physical correction.

rootDir = fileparts(mfilename('fullpath'));
projectDir = fileparts(rootDir);

cfg.projectDir = projectDir;
cfg.archiveDir = fullfile(projectDir,'AI_CYCLE_ARCHIVE');
cfg.resultDir = fullfile(projectDir,'AI_CONTINUOUS_RESULTS');
cfg.modelDir = fullfile(projectDir,'AI_MODELS_CONTINUOUS');

% Periodic retraining policy. User-adjustable workflow settings.
cfg.minCyclesForTraining = 10;
cfg.newCyclesPerRetrain = 5;

% Candidate acceptance: shadow / Step-9 model only.
cfg.maxAllowedTestDegradationPct = 5.0;
cfg.requireValidationImprovement = true;

% Current TCN temporal definition.
cfg.windowSeconds = 0.20;
cfg.horizonSeconds = 0.05;
cfg.strideSeconds = 0.02;

% Absolute safety invariant.
cfg.physicalCorrectionEnable = false;

% Background training is launched in a separate MATLAB process so the
% Simulink/Simscape factory model can keep running with StopTime = inf.
cfg.useExternalMatlabProcess = true;

end
