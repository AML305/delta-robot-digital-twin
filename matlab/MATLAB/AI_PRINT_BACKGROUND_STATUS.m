function AI_PRINT_BACKGROUND_STATUS()
% Print a newly completed background training report once in the main session.

cfg = AI_CONTINUOUS_CONFIG();
statusFile = fullfile(cfg.modelDir,'AI_BACKGROUND_STATUS.mat');

persistent lastStamp

if ~isfile(statusFile)
    return;
end

S = load(statusFile,'Status');
if ~isfield(S,'Status')
    return;
end

stamp = string(S.Status.timestamp);

if ~isempty(lastStamp) && stamp == lastStamp
    return;
end
lastStamp = stamp;

fprintf('\n============================================================\n');
fprintf('BACKGROUND TCN TRAINING STATUS\n');
fprintf('============================================================\n');
fprintf('Time                   : %s\n',stamp);
fprintf('Status                 : %s\n',S.Status.state);
if isfield(S.Status,'cycles')
    fprintf('Cycles                 : %d\n',S.Status.cycles);
end
if isfield(S.Status,'windows')
    fprintf('Windows                : %d\n',S.Status.windows);
end
if isfield(S.Status,'candidateValResidual')
    fprintf('Candidate val residual : %.6f mm\n',S.Status.candidateValResidual);
    fprintf('Candidate test residual: %.6f mm\n',S.Status.candidateTestResidual);
end
if isfield(S.Status,'pendingPromotion')
    fprintf('Pending promotion      : %d\n',S.Status.pendingPromotion);
end
fprintf('Physical correction    : OFF\n');
fprintf('============================================================\n');

end
