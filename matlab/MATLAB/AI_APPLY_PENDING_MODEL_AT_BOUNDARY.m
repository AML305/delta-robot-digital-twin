function applied = AI_APPLY_PENDING_MODEL_AT_BOUNDARY(cycleId)
% Atomically promote a previously validated pending model at a cycle boundary.
% Physical correction remains OFF.

cfg = AI_CONTINUOUS_CONFIG();
pending = fullfile(cfg.projectDir,'AI_Error_Model_PENDING.mat');
active = fullfile(cfg.projectDir,'AI_Error_Model.mat');

applied = false;

if ~isfile(pending)
    return;
end

P = load(pending,'AI_Error_Model');
assert(isfield(P,'AI_Error_Model'),'Pending model file is invalid.');
assert(~P.AI_Error_Model.physicalEnable, ...
    'Refusing to promote a model with physicalEnable=true.');

if isfile(active)
    stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
    backup = fullfile(cfg.modelDir,sprintf('AI_Error_Model_BACKUP_%s.mat',stamp));
    copyfile(active,backup,'f');
end

movefile(pending,active,'f');
applied = true;

fprintf('\nAI MODEL PROMOTED AT SAFE CYCLE BOUNDARY\n');
fprintf('Boundary cycle_done_id : %u\n',uint32(cycleId));
fprintf('Active model           : AI_Error_Model.mat\n');
fprintf('Physical correction    : OFF\n');

end
