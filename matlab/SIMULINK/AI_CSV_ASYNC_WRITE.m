function [write_mode,pending_writes,error_count] = AI_CSV_ASYNC_WRITE(T,filename)
% ================================================================
% AI_CSV_ASYNC_WRITE
%
% Normal:
%   [mode,pending] = AI_CSV_ASYNC_WRITE(T,filename)
%
% Wait all pending writes:
%   [mode,pending,errors] = AI_CSV_ASYNC_WRITE('wait',120)
%
% Status:
%   AI_CSV_ASYNC_WRITE('status')
%
% Important:
%   STOP Simulink will not be considered complete until
%   pending_writes == 0.
% ================================================================

persistent writeFutures
persistent fallbackWarned
persistent totalWriteErrors
persistent lastFilename

if isempty(writeFutures)
    writeFutures = {};
end

if isempty(fallbackWarned)
    fallbackWarned = false;
end

if isempty(totalWriteErrors)
    totalWriteErrors = 0;
end

if isempty(lastFilename)
    lastFilename = '';
end

write_mode = 'UNKNOWN';
pending_writes = 0;
error_count = 0;


%% ===============================================================
% COMMAND MODE
% ================================================================

if nargin >= 1 && ...
        (ischar(T) || isstring(T))

    action = lower(string(T));


    % ------------------------------------------------------------
    % STATUS
    % ------------------------------------------------------------
    if action == "status"

        [writeFutures,newErrors] = ...
            cleanupFinished( ...
                writeFutures);

        totalWriteErrors = ...
            totalWriteErrors + newErrors;

        pending_writes = ...
            numel(writeFutures);

        write_mode = ...
            'STATUS';

        error_count = ...
            totalWriteErrors;

        publishStatus( ...
            write_mode, ...
            pending_writes, ...
            totalWriteErrors, ...
            lastFilename);

        fprintf('\n');
        fprintf('========== CSV ASYNC STATUS ==========\n');
        fprintf('Pending writes     : %d\n',pending_writes);
        fprintf('Total write errors : %d\n',totalWriteErrors);
        fprintf('Last file          : %s\n',lastFilename);
        fprintf('======================================\n');

        return;
    end


    % ------------------------------------------------------------
    % WAIT
    % ------------------------------------------------------------
    if action == "wait"

        timeout_s = 120;

        if nargin >= 2 && ...
                isnumeric(filename) && ...
                isscalar(filename) && ...
                isfinite(filename) && ...
                filename > 0

            timeout_s = ...
                double(filename);
        end


        errors_before = ...
            totalWriteErrors;


        fprintf('\n');
        fprintf('Waiting for background CSV writes...\n');


        t0 = tic;


        while true

            [writeFutures,newErrors] = ...
                cleanupFinished( ...
                    writeFutures);


            totalWriteErrors = ...
                totalWriteErrors + ...
                newErrors;


            pending_writes = ...
                numel(writeFutures);


            if pending_writes == 0

                write_mode = ...
                    'WAIT_COMPLETE';

                break;
            end


            if toc(t0) >= timeout_s

                write_mode = ...
                    'WAIT_TIMEOUT';

                break;
            end


            pause(0.05);

        end


        error_count = ...
            totalWriteErrors - ...
            errors_before;


        pending_writes = ...
            numel(writeFutures);


        if pending_writes == 0

            fprintf( ...
                'All background CSV writes completed.\n');

        else

            fprintf( ...
                2, ...
                ['[CSV WRITE TIMEOUT] ' ...
                 '%d write(s) still pending after %.1f s.\n'], ...
                pending_writes, ...
                timeout_s);

        end


        if error_count > 0

            fprintf( ...
                2, ...
                '[CSV WRITE ERROR] New write errors = %d\n', ...
                error_count);

        end


        publishStatus( ...
            write_mode, ...
            pending_writes, ...
            totalWriteErrors, ...
            lastFilename);

        return;
    end


    error( ...
        'AI_CSV_ASYNC_WRITE:BadCommand', ...
        'Unknown command: %s', ...
        action);

end


%% ===============================================================
% NORMAL TABLE WRITE
% ================================================================

if nargin < 2

    error( ...
        'AI_CSV_ASYNC_WRITE:MissingInput', ...
        'Table and filename are required.');

end


if ~istable(T)

    error( ...
        'AI_CSV_ASYNC_WRITE:BadInput', ...
        'First input must be a table.');

end


filename = ...
    char(string(filename));


lastFilename = ...
    filename;


%% ===============================================================
% CLEAN PREVIOUS FINISHED FUTURES
% ================================================================

[writeFutures,newErrors] = ...
    cleanupFinished( ...
        writeFutures);


totalWriteErrors = ...
    totalWriteErrors + ...
    newErrors;


%% ===============================================================
% SUBMIT NEW BACKGROUND WRITE
% ================================================================

write_mode = ...
    'BACKGROUND';


try

    p = ...
        backgroundPool;


    f = ...
        parfeval( ...
            p, ...
            @writetable, ...
            0, ...
            T, ...
            filename);


    writeFutures{end+1} = ...
        f;


catch ME

    write_mode = ...
        'SYNCHRONOUS_FALLBACK';


    if ~fallbackWarned

        fprintf( ...
            2, ...
            ['\n[AI CSV WARNING]\n' ...
             'backgroundPool unavailable.\n' ...
             'Using synchronous writetable.\n' ...
             'Reason: %s\n\n'], ...
            ME.message);


        fallbackWarned = true;

    end


    try

        writetable( ...
            T, ...
            filename);

    catch writeME

        totalWriteErrors = ...
            totalWriteErrors + 1;


        error_count = ...
            1;


        fprintf( ...
            2, ...
            '\n[CSV WRITE ERROR]\n%s\n', ...
            writeME.message);

    end

end


%% ===============================================================
% CURRENT STATUS
% ================================================================

[writeFutures,newErrors] = ...
    cleanupFinished( ...
        writeFutures);


totalWriteErrors = ...
    totalWriteErrors + ...
    newErrors;


error_count = ...
    error_count + ...
    newErrors;


pending_writes = ...
    numel(writeFutures);


publishStatus( ...
    write_mode, ...
    pending_writes, ...
    totalWriteErrors, ...
    lastFilename);


if pending_writes >= 3

    fprintf( ...
        2, ...
        ['[AI CSV INFO] Pending writes = %d. ' ...
         'They will be awaited before logger STOP.\n'], ...
        pending_writes);

end

end


%% =================================================================
% CLEAN FINISHED FUTURES
% =================================================================

function [writeFutures,error_count] = cleanupFinished(writeFutures)

error_count = 0;


if isempty(writeFutures)
    return;
end


keep = ...
    true( ...
        size(writeFutures));


for ii = 1:numel(writeFutures)

    f = ...
        writeFutures{ii};


    try

        stateNow = ...
            char(f.State);


        if strcmpi( ...
                stateNow, ...
                'finished')

            % -----------------------------------------------------
            % Check asynchronous error
            % -----------------------------------------------------
            try

                err = ...
                    f.Error;


                if ~isempty(err)

                    error_count = ...
                        error_count + 1;


                    fprintf( ...
                        2, ...
                        '\n[BACKGROUND CSV ERROR]\n%s\n', ...
                        err.message);

                end

            catch
            end


            keep(ii) = false;

        end


    catch ME

        % If the Future itself is no longer valid, remove it and
        % count this as an error instead of leaving a permanent
        % pending write.
        keep(ii) = false;


        error_count = ...
            error_count + 1;


        fprintf( ...
            2, ...
            '\n[BACKGROUND FUTURE ERROR]\n%s\n', ...
            ME.message);

    end

end


writeFutures = ...
    writeFutures(keep);

end


%% =================================================================
% PUBLISH STATUS
% =================================================================

function publishStatus( ...
    write_mode, ...
    pending_writes, ...
    total_errors, ...
    last_filename)

try

    S = struct;


    S.write_mode = ...
        write_mode;


    S.pending_writes = ...
        pending_writes;


    S.total_write_errors = ...
        total_errors;


    S.last_filename = ...
        last_filename;


    S.timestamp = ...
        datetime('now');


    assignin( ...
        'base', ...
        'AI_CSV_Async_Status', ...
        S);

catch
end

end