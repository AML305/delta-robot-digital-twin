function info = AI_CHECK_STREAM(AI_Stream_Log)
% Check that a completed Simulink run produced the expected 47-column AI stream.

if nargin < 1
    if evalin('base','exist(''AI_Stream_Log'',''var'')') ~= 1
        error(['AI_Stream_Log does not exist yet. This is expected BEFORE a data-collection run.' newline ...
               'Run the V2 Simulink model while ROS2/STM32 telemetry is active, execute robot Moves,' newline ...
               'stop the simulation, then run AI_CHECK_STREAM or AI_RUN_ALL.']);
    end
    AI_Stream_Log = evalin('base','AI_Stream_Log');
end

A = double(AI_Stream_Log);
sz = size(A);

if ndims(A) == 3 && sz(1) == 1 && sz(2) == 47
    A = reshape(permute(A,[3 2 1]), sz(3), 47);
elseif ismatrix(A) && size(A,2) == 47
    % already N x 47
elseif ismatrix(A) && size(A,1) == 47
    A = A.';
else
    error('Unexpected AI_Stream_Log size: %s. Expected 1x47xN or Nx47.', mat2str(sz));
end

finiteCore = all(isfinite(A(:,1:21)),2);
motion = A(:,40) == 1;
movePositive = A(:,41) > 0;
valid = finiteCore & motion & movePositive;

validMoves = unique(A(valid,41),'stable');

info = struct();
info.raw_size = sz;
info.total_samples = size(A,1);
info.valid_motion_samples = nnz(valid);
info.usable_move_ids = validMoves(:).';
info.usable_move_count = numel(validMoves);

fprintf('\n============================================================\n');
fprintf('AI STREAM CHECK: PASS\n');
fprintf('Raw logged size          : %s\n', mat2str(sz));
fprintf('Normalized size          : %d x 47\n', size(A,1));
fprintf('Valid motion samples     : %d\n', info.valid_motion_samples);
fprintf('Usable Move IDs          : %d\n', info.usable_move_count);
if ~isempty(validMoves)
    fprintf('Move ID range            : %.0f -> %.0f\n', validMoves(1), validMoves(end));
end
fprintf('============================================================\n');
end
