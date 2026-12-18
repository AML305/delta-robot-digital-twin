function AI_CYCLE_COMMIT_CSV20( ...
    buf, ...
    n, ...
    cycle_id, ...
    cycle_start_us, ...
    cycle_finish_us, ...
    overflow, ...
    varargin)
% ================================================================
% DELTA ROBOT - STRICT 20 COLUMN CSV EXPORT
%
% Legacy Simulink call:
%
% AI_CYCLE_COMMIT_CSV20(
%     buf,n,id,start_us,finish_us,overflow)
%
% Direct ROS call:
%
% AI_CYCLE_COMMIT_CSV20(
%     buf,n,id,start_us,finish_us,overflow,'ROS_DIRECT')
%
% If direct ROS capture is active, the old Simulink commit is
% suppressed. This prevents duplicate/gapped CSV files.
% ================================================================


%% ===============================================================
% SOURCE
% ================================================================

source_tag = ...
    'SIMULINK';


if ~isempty(varargin)

    source_tag = ...
        char( ...
            string( ...
                varargin{1}));

end


try

    directActive = ...
        evalin( ...
            'base', ...
            ['exist(''AI_ROS_CSV_DIRECT_ACTIVE'',''var'') ' ...
             '&& AI_ROS_CSV_DIRECT_ACTIVE']);

catch

    directActive = false;

end


if directActive && ...
   strcmpi( ...
       source_tag, ...
       'SIMULINK')

    return;

end


%% ===============================================================
% SAMPLE COUNT
% ================================================================

n = ...
    floor( ...
        double(n));


if ~isfinite(n) || ...
   n <= 0

    warning( ...
        'AI_CYCLE_COMMIT_CSV20:EmptyCycle', ...
        'Cycle %.0f has no samples.', ...
        double(cycle_id));

    return;

end


%% ===============================================================
% BUFFER WIDTH
% ================================================================

if size(buf,2) < 47

    warning( ...
        'AI_CYCLE_COMMIT_CSV20:BadWidth', ...
        'Buffer has %d columns; 47 are required.', ...
        size(buf,2));

    return;

end


n = ...
    min( ...
        n, ...
        size(buf,1));


D = ...
    double( ...
        buf(1:n,1:47));


%% ===============================================================
% FINITE ROW CHECK
% ================================================================

finite_rows = ...
    all( ...
        isfinite(D), ...
        2);


bad_row_count = ...
    sum( ...
        ~finite_rows);


D = ...
    D(finite_rows,:);


if isempty(D)

    warning( ...
        'AI_CYCLE_COMMIT_CSV20:NoFiniteData', ...
        'Cycle %.0f contains no finite rows.', ...
        double(cycle_id));

    return;

end


overflow_flag = ...
    logical(overflow);


training_valid = ...
    (~overflow_flag) && ...
    (bad_row_count == 0);


%% ===============================================================
% JOINT ERROR CHECK
% ================================================================

eq_calculated = ...
    D(:,2:4) - ...
    D(:,5:7);


eq_logged = ...
    D(:,14:16);


eq_check = ...
    max( ...
        abs( ...
            eq_calculated - ...
            eq_logged), ...
        [], ...
        1);


%% ===============================================================
% CARTESIAN ERROR CHECK
% ================================================================

exyz_calculated = ...
    D(:,8:10) - ...
    D(:,11:13);


exyz_logged = ...
    D(:,17:19);


exyz_check = ...
    max( ...
        abs( ...
            exyz_calculated - ...
            exyz_logged), ...
        [], ...
        1);


tol_joint = 1e-9;

tol_xyz = 1e-6;


if any(eq_check > tol_joint) || ...
   any(exyz_check > tol_xyz)

    training_valid = false;

end


%% ===============================================================
% CYCLE ID
% ================================================================

cycle_id_raw = ...
    double(cycle_id);


if ~isfinite(cycle_id_raw) || ...
   cycle_id_raw <= 0

    cid = ...
        uint32(0);

    training_valid = false;

else

    cid = ...
        uint32( ...
            round( ...
                cycle_id_raw));

end


%% ===============================================================
% CYCLE TIMESTAMP
% ================================================================

start_raw = ...
    double(cycle_start_us);


finish_raw = ...
    double(cycle_finish_us);


timestamp_valid = ...
    isfinite(start_raw) && ...
    isfinite(finish_raw) && ...
    start_raw >= 0 && ...
    finish_raw >= 0;


timestamp_wrap32 = false;


if timestamp_valid

    cstart = ...
        uint64( ...
            round(start_raw));


    cfinish = ...
        uint64( ...
            round(finish_raw));


    cstart_eval = ...
        double(cstart);


    cfinish_eval = ...
        double(cfinish);


    %% -----------------------------------------------------------
    % SUPPORT LEGACY 32-BIT MICROSECOND WRAP
    % -----------------------------------------------------------

    if cfinish_eval < cstart_eval

        WRAP32_US = ...
            4294967296.0;


        if cstart_eval < WRAP32_US && ...
           cfinish_eval < WRAP32_US

            cfinish_eval = ...
                cfinish_eval + ...
                WRAP32_US;


            timestamp_wrap32 = true;

        else

            timestamp_valid = false;

            training_valid = false;

        end

    end

else

    cstart = uint64(0);

    cfinish = uint64(0);

    cstart_eval = NaN;

    cfinish_eval = NaN;

    training_valid = false;

end


%% ===============================================================
% AUTHORITATIVE DATA TIME
% ================================================================

t_sync = ...
    D(:,1);


if numel(t_sync) > 1

    dt_sync = ...
        diff(t_sync);

else

    dt_sync = [];

end


%% ===============================================================
% TIMESTAMP VALIDATION
% ================================================================

time_backward_count = ...
    sum( ...
        dt_sync < -1e-9);


duplicate_time_count = ...
    sum( ...
        abs(dt_sync) <= 1e-12);


positive_dt = ...
    dt_sync( ...
        dt_sync > 0);


%% ===============================================================
% SAMPLING RULES
% ================================================================

NOMINAL_DT_S = ...
    0.010;


MAX_VALID_DT_S = ...
    0.015;


MIN_VALID_DT_S = ...
    0.005;


MEDIAN_TOL_S = ...
    0.001;


if isempty(positive_dt)

    median_dt_s = NaN;

    min_dt_s = NaN;

    max_dt_s = NaN;

    estimated_fs_hz = NaN;

    gap20_count = 0;

    missed_frame_estimate = 0;

    sampling_valid = false;

else

    median_dt_s = ...
        median(positive_dt);


    min_dt_s = ...
        min(positive_dt);


    max_dt_s = ...
        max(positive_dt);


    estimated_fs_hz = ...
        1 / median_dt_s;


    gap20_count = ...
        sum( ...
            positive_dt > 0.020);


    sample_steps = ...
        max( ...
            round( ...
                positive_dt / ...
                NOMINAL_DT_S), ...
            1);


    missed_frame_estimate = ...
        sum( ...
            max( ...
                sample_steps - 1, ...
                0));


    sampling_valid = ...
        (time_backward_count == 0) && ...
        (duplicate_time_count == 0) && ...
        (gap20_count == 0) && ...
        (missed_frame_estimate == 0) && ...
        (min_dt_s >= MIN_VALID_DT_S) && ...
        (max_dt_s <= MAX_VALID_DT_S) && ...
        (abs( ...
            median_dt_s - ...
            NOMINAL_DT_S) <= ...
            MEDIAN_TOL_S);

end


if ~sampling_valid

    training_valid = false;

end


%% ===============================================================
% CYCLE RELATIVE TIME
% ================================================================

cycle_time_s = ...
    t_sync - ...
    t_sync(1);


cycle_time_s( ...
    cycle_time_s < 0 & ...
    cycle_time_s > -1e-9) = 0;


if any( ...
        cycle_time_s < -1e-9)

    training_valid = false;

end


%% ===============================================================
% MOVE ID / MOVE TIME
% ================================================================

move_id = ...
    D(:,41);


N = ...
    size(D,1);


move_time_s = ...
    zeros(N,1);


current_move = ...
    move_id(1);


move_start_time = ...
    t_sync(1);


for k = 2:N

    if move_id(k) ~= current_move

        current_move = ...
            move_id(k);


        move_start_time = ...
            t_sync(k);

    end


    move_time_s(k) = ...
        t_sync(k) - ...
        move_start_time;


    if move_time_s(k) < 0 && ...
       move_time_s(k) > -1e-9

        move_time_s(k) = 0;

    end

end


if any( ...
        move_time_s < -1e-9)

    training_valid = false;

end


%% ===============================================================
% BUILD 20 COLUMN DATASET
% ================================================================

AI = ...
    zeros(N,20);


AI(:,1) = ...
    double(cid);


AI(:,2) = ...
    t_sync;


AI(:,3) = ...
    cycle_time_s;


AI(:,4) = ...
    move_id;


AI(:,5) = ...
    move_time_s;


AI(:,6:8) = ...
    D(:,2:4);


AI(:,9:11) = ...
    D(:,5:7);


AI(:,12:14) = ...
    D(:,14:16);


AI(:,15:17) = ...
    D(:,8:10);


AI(:,18:20) = ...
    D(:,17:19);


%% ===============================================================
% COLUMN NAMES
% ================================================================

Names = { ...
    'cycle_id', ...
    't_sync_s', ...
    'cycle_time_s', ...
    'move_id', ...
    'move_time_s', ...
    'q1_cmd_rad', ...
    'q2_cmd_rad', ...
    'q3_cmd_rad', ...
    'q1_actual_rad', ...
    'q2_actual_rad', ...
    'q3_actual_rad', ...
    'e_q1_rad', ...
    'e_q2_rad', ...
    'e_q3_rad', ...
    'x_cmd_mm', ...
    'y_cmd_mm', ...
    'z_cmd_mm', ...
    'e_x_mm', ...
    'e_y_mm', ...
    'e_z_mm'};


if size(AI,2) ~= 20 || ...
   numel(Names) ~= 20

    error( ...
        'AI_CYCLE_COMMIT_CSV20:SchemaError', ...
        'Dataset must contain exactly 20 columns.');

end


T = ...
    array2table( ...
        AI, ...
        'VariableNames', ...
        Names);


%% ===============================================================
% CYCLE DURATION
% ================================================================

if timestamp_valid

    cycle_duration_s = ...
        ( ...
        cfinish_eval - ...
        cstart_eval) * ...
        1e-6;

else

    cycle_duration_s = NaN;

end


%% ===============================================================
% OUTPUT FOLDER
% ================================================================

baseFolder = pwd;


try

    if evalin( ...
            'base', ...
            'exist(''AI_CSV_BASE_FOLDER'',''var'')')

        candidateFolder = ...
            evalin( ...
                'base', ...
                'AI_CSV_BASE_FOLDER');


        if ischar(candidateFolder) || ...
           isstring(candidateFolder)

            candidateFolder = ...
                char(candidateFolder);


            if exist( ...
                    candidateFolder, ...
                    'dir')

                baseFolder = ...
                    candidateFolder;

            end

        end


    else

        mdl = bdroot;


        if ~isempty(mdl)

            modelFile = ...
                get_param( ...
                    mdl, ...
                    'FileName');


            if ~isempty(modelFile)

                baseFolder = ...
                    fileparts( ...
                        modelFile);

            end

        end

    end

catch
end


rootFolder = ...
    fullfile( ...
        baseFolder, ...
        'AI_CSV_Data');


%% ===============================================================
% VALID / REJECTED
% ================================================================

if training_valid

    outputFolder = ...
        fullfile( ...
            rootFolder, ...
            'Valid');

else

    outputFolder = ...
        fullfile( ...
            rootFolder, ...
            'Rejected');

end


if ~exist( ...
        outputFolder, ...
        'dir')

    mkdir(outputFolder);

end


%% ===============================================================
% FILE NAME
% ================================================================

filename = ...
    fullfile( ...
        outputFolder, ...
        sprintf( ...
            'Cycle_%06d_Start_%.0f.csv', ...
            double(cid), ...
            double(cstart)));


if exist( ...
        filename, ...
        'file')

    stamp = ...
        char( ...
            datetime( ...
                'now', ...
                'Format', ...
                'yyyyMMdd_HHmmss_SSS'));


    filename = ...
        fullfile( ...
            outputFolder, ...
            sprintf( ...
                'Cycle_%06d_Start_%.0f_%s.csv', ...
                double(cid), ...
                double(cstart), ...
                stamp));

end


%% ===============================================================
% WRITE USING EXISTING ASYNC WRITER
% ================================================================

[write_mode,pending_writes] = ...
    AI_CSV_ASYNC_WRITE( ...
        T, ...
        filename);


%% ===============================================================
% SUMMARY
% ================================================================

summary = struct;


summary.source = ...
    source_tag;


summary.cycle_id = ...
    double(cid);


summary.samples = ...
    height(T);


summary.columns = ...
    width(T);


summary.start_us = ...
    double(cstart);


summary.finish_us = ...
    double(cfinish);


summary.timestamp_wrap32 = ...
    timestamp_wrap32;


summary.cycle_duration_s = ...
    cycle_duration_s;


summary.training_valid = ...
    logical(training_valid);


summary.sampling_valid = ...
    logical(sampling_valid);


summary.overflow = ...
    overflow_flag;


summary.bad_rows = ...
    double(bad_row_count);


summary.time_backward_count = ...
    double(time_backward_count);


summary.duplicate_time_count = ...
    double(duplicate_time_count);


summary.gap20_count = ...
    double(gap20_count);


summary.missed_frame_estimate = ...
    double(missed_frame_estimate);


summary.min_dt_s = ...
    min_dt_s;


summary.median_dt_s = ...
    median_dt_s;


summary.max_dt_s = ...
    max_dt_s;


summary.estimated_fs_hz = ...
    estimated_fs_hz;


summary.eq_check_max_rad = ...
    eq_check;


summary.exyz_check_max_mm = ...
    exyz_check;


summary.file = ...
    filename;


summary.csv_write_mode = ...
    write_mode;


summary.pending_writes = ...
    pending_writes;


assignin( ...
    'base', ...
    'Last_AI_Cycle_CSV', ...
    summary);


%% ===============================================================
% REPORT
% ================================================================

fprintf('\n');

fprintf( ...
    '============================================================\n');

fprintf( ...
    ' DELTA ROBOT - AI DATASET EXPORT\n');

fprintf( ...
    '============================================================\n');


fprintf( ...
    'Source            : %s\n', ...
    source_tag);


fprintf( ...
    'Cycle ID          : %u\n', ...
    cid);


fprintf( ...
    'Samples           : %d\n', ...
    height(T));


fprintf( ...
    'Columns           : %d\n', ...
    width(T));


fprintf( ...
    'Cycle duration    : %.6f s\n', ...
    cycle_duration_s);


fprintf( ...
    'Median sample dt  : %.6f s\n', ...
    median_dt_s);


fprintf( ...
    'Estimated Fs      : %.3f Hz\n', ...
    estimated_fs_hz);


fprintf( ...
    'Min sample dt     : %.6f s\n', ...
    min_dt_s);


fprintf( ...
    'Max sample gap    : %.6f s\n', ...
    max_dt_s);


fprintf( ...
    'Gaps >20 ms       : %d\n', ...
    gap20_count);


fprintf( ...
    'Missed estimated  : %d\n', ...
    missed_frame_estimate);


fprintf( ...
    'Duplicate time    : %d\n', ...
    duplicate_time_count);


fprintf( ...
    'Backward time     : %d\n', ...
    time_backward_count);


fprintf( ...
    'Overflow          : %d\n', ...
    overflow_flag);


fprintf( ...
    'Bad rows          : %d\n', ...
    bad_row_count);


fprintf( ...
    'Joint check       : %.3e  %.3e  %.3e rad\n', ...
    eq_check(1), ...
    eq_check(2), ...
    eq_check(3));


fprintf( ...
    'XYZ check         : %.3e  %.3e  %.3e mm\n', ...
    exyz_check(1), ...
    exyz_check(2), ...
    exyz_check(3));


fprintf( ...
    'Sampling valid    : %d\n', ...
    sampling_valid);


fprintf( ...
    'Training valid    : %d\n', ...
    training_valid);


fprintf( ...
    'CSV write mode    : %s\n', ...
    write_mode);


fprintf( ...
    'Pending writes    : %d\n', ...
    pending_writes);


fprintf( ...
    '\nCSV file:\n%s\n', ...
    filename);


fprintf( ...
    '============================================================\n');

end