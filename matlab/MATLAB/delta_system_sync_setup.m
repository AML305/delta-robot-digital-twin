function delta_system_sync_setup(action)
% ================================================================
% ROBOT DELTA - DIRECT ROS CAPTURE + SAFE CSV FLUSH
%
% START:
%   delta_system_sync_setup
%
% STATUS:
%   delta_system_sync_setup('status')
%
% STOP + FLUSH:
%   delta_system_sync_setup('stopcsv')
%
% ARCHITECTURE
%
% During Simulink RUN:
%
% STM32
%   -> ROS2 /delta/digital_twin_state
%       -> Simulink / Simscape
%       -> MATLAB ROS callback
%            -> RAM ONLY
%
% During Simulink STOP:
%
% Stop ROS subscriber
%   -> process completed cycles
%   -> FK
%   -> validate
%   -> AI_CYCLE_COMMIT_CSV20
%   -> AI_CSV_ASYNC_WRITE
%   -> WAIT until all CSV files are physically written
%
% ================================================================

if nargin < 1
    action = 'start';
end

action = lower(string(action));


%% ================================================================
% STATUS
% ================================================================

if action == "status"

    CSV_ENGINE('status', []);

    return;

end


%% ================================================================
% STOP CAPTURE + FLUSH ALL CSV
% ================================================================

if action == "stopcsv"

    fprintf('\n');
    fprintf('============================================\n');
    fprintf(' DIRECT ROS CAPTURE - STOP REQUEST\n');
    fprintf('============================================\n');


    %% ------------------------------------------------------------
    % Disable callback first
    % ------------------------------------------------------------

    try
        assignin( ...
            'base', ...
            'AI_ROS_CSV_DIRECT_ACTIVE', ...
            false);
    catch
    end


    %% ------------------------------------------------------------
    % Destroy subscriber BEFORE heavy processing
    % ------------------------------------------------------------

    try
        evalin( ...
            'base', ...
            'clear subCSV cbCSV');
    catch
    end


    % Allow any callback already executing to finish.
    pause(0.20);


    %% ------------------------------------------------------------
    % Process RAM + write CSV + wait until writes finish
    % ------------------------------------------------------------

    CSV_ENGINE( ...
        'stop_and_flush', ...
        []);


    %% ------------------------------------------------------------
    % Release remaining ROS objects
    % ------------------------------------------------------------

    try
        evalin( ...
            'base', ...
            'clear pubAI cmd nodeAI');
    catch
    end


    fprintf('\n');
    fprintf('Direct ROS capture stopped.\n');
    fprintf('All completed cycles were flushed to CSV.\n');
    fprintf('============================================\n\n');

    return;

end


%% ================================================================
% START
% ================================================================

if action ~= "start"

    error( ...
        'delta_system_sync_setup:BadAction', ...
        'Unknown action: %s', ...
        action);

end


%% ================================================================
% PROJECT PATH
% ================================================================

matlabDir = ...
    fileparts( ...
        mfilename('fullpath'));


projectRoot = ...
    fileparts(matlabDir);


simulinkDir = ...
    fullfile( ...
        projectRoot, ...
        'SIMULINK');


addpath(matlabDir);
addpath(simulinkDir);


assert( ...
    exist('AI_CYCLE_COMMIT_CSV20','file') == 2, ...
    'AI_CYCLE_COMMIT_CSV20.m not found.');


assert( ...
    exist('AI_CSV_ASYNC_WRITE','file') == 2, ...
    'AI_CSV_ASYNC_WRITE.m not found.');


%% ================================================================
% CLEAN PREVIOUS ROS SESSION
% ================================================================

try

    assignin( ...
        'base', ...
        'AI_ROS_CSV_DIRECT_ACTIVE', ...
        false);

catch
end


try

    evalin( ...
        'base', ...
        'clear subCSV cbCSV pubAI cmd nodeAI');

catch
end


pause(0.05);


%% ================================================================
% RESET RAM ENGINE
% ================================================================

CSV_ENGINE( ...
    'reset', ...
    []);


%% ================================================================
% ROS2 NODE
% ================================================================

nodeAI = ...
    ros2node( ...
        '/matlab_delta_ai');


%% ================================================================
% CONTROL PUBLISHER
% ================================================================

pubAI = ...
    ros2publisher( ...
        nodeAI, ...
        '/delta/control_command', ...
        'delta_msgs/ControlCommand');


cmd = ...
    ros2message(pubAI);


cmd.command_id = uint32(0);
cmd.command_type = uint8(0);
cmd.apply_policy = uint8(0);

cmd.target_q1_rad = 0.0;
cmd.target_q2_rad = 0.0;
cmd.target_q3_rad = 0.0;

cmd.target_x_mm = 0.0;
cmd.target_y_mm = 0.0;
cmd.target_z_mm = 0.0;

cmd.correction_q1_rad = 0.0;
cmd.correction_q2_rad = 0.0;
cmd.correction_q3_rad = 0.0;

cmd.velocity_scale = 1.0;
cmd.acceleration_scale = 1.0;
cmd.jerk_scale = 1.0;

cmd.ai_parameters = zeros(8,1);

cmd.ai_model_version = uint32(0);

cmd.confidence = 1.0;

cmd.correction_enabled = false;
cmd.profile_enabled = false;


%% ================================================================
% DIRECT ROS SUBSCRIBER
%
% Callback is intentionally lightweight.
%
% NO:
%   - FK
%   - table creation
%   - CSV writing
%   - per-cycle fprintf
%
% during Simulink RUN.
% ================================================================

cbCSV = ...
    @(varargin) ...
    CSV_ENGINE( ...
        'frame', ...
        varargin{end});


subCSV = ...
    ros2subscriber( ...
        nodeAI, ...
        '/delta/digital_twin_state', ...
        'delta_msgs/DigitalTwinState', ...
        cbCSV, ...
        'History','keeplast', ...
        'Depth',20000, ...
        'Reliability','reliable', ...
        'Durability','volatile');


%% ================================================================
% SAVE ROS OBJECTS IN BASE WORKSPACE
% ================================================================

assignin( ...
    'base', ...
    'nodeAI', ...
    nodeAI);


assignin( ...
    'base', ...
    'pubAI', ...
    pubAI);


assignin( ...
    'base', ...
    'cmd', ...
    cmd);


assignin( ...
    'base', ...
    'cbCSV', ...
    cbCSV);


assignin( ...
    'base', ...
    'subCSV', ...
    subCSV);


assignin( ...
    'base', ...
    'AI_CSV_BASE_FOLDER', ...
    simulinkDir);


% Enable capture only after all objects are ready.
assignin( ...
    'base', ...
    'AI_ROS_CSV_DIRECT_ACTIVE', ...
    true);


fprintf('\n');
fprintf('============================================\n');
fprintf(' DIRECT ROS RAM CAPTURE STARTED\n');
fprintf('============================================\n');
fprintf('Topic       : /delta/digital_twin_state\n');
fprintf('QoS         : Reliable / KeepLast / Depth 20000\n');
fprintf('Clock       : STM32 timestamp_us\n');
fprintf('Run mode    : CAPTURE TO RAM ONLY\n');
fprintf('CSV write   : ONLY WHEN SIMULINK STOPS\n');
fprintf('Simscape    : unchanged\n');
fprintf('============================================\n\n');

end


%% =================================================================
% CSV / RAM ENGINE
% =================================================================

function CSV_ENGINE(action, msg)

persistent S

action = ...
    lower(string(action));


%% ================================================================
% RESET
% ================================================================

if action == "reset"

    S = ...
        initState();


    publishStatus(S);

    return;

end


%% ================================================================
% STATUS
% ================================================================

if action == "status"

    if isempty(S)

        fprintf( ...
            'Direct ROS capture engine is not initialized.\n');

        return;

    end


    printStatus(S);

    return;

end


%% ================================================================
% STOP + FLUSH
% ================================================================

if action == "stop_and_flush"

    if isempty(S)

        fprintf( ...
            'No RAM capture data to flush.\n');

        return;

    end


    %% ------------------------------------------------------------
    % Discard unfinished cycle
    % ------------------------------------------------------------

    if S.active_id ~= uint32(0) && ...
       S.n > 0

        S.partial_discarded = ...
            S.partial_discarded + 1;


        fprintf( ...
            'Partial Cycle %u discarded (%d samples).\n', ...
            S.active_id, ...
            S.n);


        S = ...
            resetCurrentCycle(S);

    end


    %% ------------------------------------------------------------
    % Final capture status
    % ------------------------------------------------------------

    fprintf('\n');
    fprintf('============================================\n');
    fprintf(' DIRECT ROS CAPTURE FINAL STATUS\n');
    fprintf('============================================\n');


    printStatus(S);


    totalToFlush = ...
        S.completed_n;


    fprintf('\n');
    fprintf( ...
        'Completed cycles in RAM : %d\n', ...
        totalToFlush);


    %% ------------------------------------------------------------
    % No cycle available
    % ------------------------------------------------------------

    if totalToFlush == 0

        fprintf( ...
            'No completed cycles to export.\n');


        % There may theoretically still be a previous async write.
        [wait_mode, pending_writes, async_errors] = ...
            AI_CSV_ASYNC_WRITE( ...
                'wait', ...
                120);


        S.flush_errors = ...
            S.flush_errors + ...
            async_errors;


        if pending_writes > 0

            S.flush_errors = ...
                S.flush_errors + 1;

        end


        fprintf('\n');
        fprintf('CSV write state : %s\n', wait_mode);
        fprintf('Pending writes  : %d\n', pending_writes);
        fprintf('Flush errors    : %d\n', S.flush_errors);


        publishStatus(S);

        return;

    end


    %% ------------------------------------------------------------
    % Heavy processing begins now.
    %
    % Subscriber has already been destroyed.
    % ------------------------------------------------------------

    fprintf('\n');
    fprintf('Starting CSV flush...\n\n');


    for k = 1:totalToFlush

        C = ...
            S.completed{k};


        try

            D47 = ...
                rawCycleTo47( ...
                    C.raw);


            AI_CYCLE_COMMIT_CSV20( ...
                D47, ...
                size(D47,1), ...
                C.cycle_id, ...
                C.start_us, ...
                C.finish_us, ...
                C.overflow, ...
                'ROS_DIRECT');


            S.flushed_cycles = ...
                S.flushed_cycles + 1;


        catch ME

            S.flush_errors = ...
                S.flush_errors + 1;


            fprintf( ...
                2, ...
                ['[CSV FLUSH ERROR] Cycle %u\n' ...
                 '%s\n'], ...
                uint32(C.cycle_id), ...
                ME.message);

        end

    end


    %% ============================================================
    % WAIT FOR ALL BACKGROUND WRITES
    % ============================================================

    fprintf('\n');
    fprintf( ...
        'Waiting for all CSV files to finish writing...\n');


    [wait_mode, ...
     pending_writes, ...
     async_errors] = ...
        AI_CSV_ASYNC_WRITE( ...
            'wait', ...
            120);


    S.flush_errors = ...
        S.flush_errors + ...
        async_errors;


    if pending_writes > 0

        S.flush_errors = ...
            S.flush_errors + 1;


        fprintf( ...
            2, ...
            ['CSV FLUSH NOT COMPLETE: ' ...
             '%d write(s) still pending.\n'], ...
            pending_writes);

    else

        fprintf( ...
            'CSV files confirmed written to disk.\n');

    end


    %% ------------------------------------------------------------
    % Release cycle RAM only after files are confirmed
    % ------------------------------------------------------------

    S.completed = ...
        cell(1,64);


    S.completed_n = 0;


    %% ------------------------------------------------------------
    % Final report
    % ------------------------------------------------------------

    fprintf('\n');
    fprintf('============================================\n');
    fprintf(' CSV FLUSH COMPLETE\n');
    fprintf('============================================\n');


    fprintf( ...
        'Flushed cycles : %d\n', ...
        S.flushed_cycles);


    fprintf( ...
        'Pending writes : %d\n', ...
        pending_writes);


    fprintf( ...
        'Flush errors   : %d\n', ...
        S.flush_errors);


    fprintf( ...
        'Write state    : %s\n', ...
        wait_mode);


    fprintf('============================================\n\n');


    publishStatus(S);

    return;

end


%% ================================================================
% FRAME CALLBACK
% ================================================================

if action ~= "frame"

    error( ...
        'CSV_ENGINE:BadAction', ...
        'Unknown CSV engine action.');

end


if isempty(S)

    S = ...
        initState();

end


%% ================================================================
% ENABLE FLAG
% ================================================================

try

    active = ...
        evalin( ...
            'base', ...
            ['exist(''AI_ROS_CSV_DIRECT_ACTIVE'',''var'') ' ...
             '&& AI_ROS_CSV_DIRECT_ACTIVE']);

catch

    active = false;

end


if ~active
    return;
end


%% ================================================================
% LIGHTWEIGHT ROS CALLBACK
% ================================================================

try

    %% ------------------------------------------------------------
    % Read lifecycle
    % ------------------------------------------------------------

    ts = ...
        double( ...
            msg.timestamp_us);


    cid = ...
        uint32( ...
            msg.cycle_id);


    doneid = ...
        uint32( ...
            msg.cycle_done_id);


    start_us = ...
        double( ...
            msg.cycle_start_us);


    finish_us = ...
        double( ...
            msg.cycle_finish_us);


    %% ------------------------------------------------------------
    % Global timestamp continuity
    % ------------------------------------------------------------

    S.total_frames = ...
        S.total_frames + 1;


    if S.have_prev

        d_us = ...
            ts - S.prev_ts;


        if d_us == 0

            S.duplicate = ...
                S.duplicate + 1;


        elseif d_us < 0

            S.backward = ...
                S.backward + 1;


        else

            d_ms = ...
                d_us * 1e-3;


            S.max_dt_ms = ...
                max( ...
                    S.max_dt_ms, ...
                    d_ms);


            if d_ms > 20

                S.gaps20 = ...
                    S.gaps20 + 1;

            end


            steps = ...
                max( ...
                    round( ...
                        d_us / 10000), ...
                    1);


            S.missed = ...
                S.missed + ...
                max( ...
                    steps - 1, ...
                    0);

        end

    end


    S.prev_ts = ts;

    S.have_prev = true;


    %% ------------------------------------------------------------
    % Startup guard
    % ------------------------------------------------------------

    if ~S.startup_initialized

        S.startup_initialized = true;


        S.last_done_id = ...
            doneid;


        if cid ~= uint32(0)

            S.startup_guard = true;

            S.startup_guard_id = ...
                cid;

        end

    end


    %% ------------------------------------------------------------
    % Handle completion first
    % ------------------------------------------------------------

    done_event = false;


    if doneid ~= uint32(0) && ...
       doneid ~= S.last_done_id

        done_event = true;


        if S.active_id == doneid

            if finish_us <= 0

                finish_us = ts;

            end


            S = ...
                queueCompletedCycle( ...
                    S, ...
                    finish_us);

        end


        S.last_done_id = ...
            doneid;

    end


    %% ------------------------------------------------------------
    % Decide whether current frame may be captured
    % ------------------------------------------------------------

    accept = true;


    if done_event && ...
       cid == doneid

        accept = false;

    end


    %% ------------------------------------------------------------
    % Startup guard handling
    % ------------------------------------------------------------

    if S.startup_guard

        if cid == uint32(0)

            S.startup_guard = false;

            S.startup_guard_id = ...
                uint32(0);

            accept = false;


        elseif cid == S.startup_guard_id

            accept = false;


        else

            S.startup_guard = false;

            S.startup_guard_id = ...
                uint32(0);

        end

    end


    %% ------------------------------------------------------------
    % Open or abort cycle
    % ------------------------------------------------------------

    if accept

        if cid == uint32(0)

            if S.active_id ~= uint32(0)

                S.aborted_cycles = ...
                    S.aborted_cycles + 1;


                S = ...
                    resetCurrentCycle(S);

            end


        elseif cid ~= S.active_id

            if S.active_id ~= uint32(0)

                S.aborted_cycles = ...
                    S.aborted_cycles + 1;


                S = ...
                    resetCurrentCycle(S);

            end


            S.active_id = ...
                cid;


            if start_us > 0

                S.active_start_us = ...
                    start_us;

            else

                S.active_start_us = ...
                    ts;

            end

        end

    end


    %% ------------------------------------------------------------
    % Store raw frame only
    % ------------------------------------------------------------

    if accept && ...
       cid ~= uint32(0) && ...
       cid == S.active_id

        if S.n < S.MAX_SAMPLES

            S.n = ...
                S.n + 1;


            S.raw(S.n,:) = ...
                rawFrame23( ...
                    msg, ...
                    ts);

        else

            S.overflow = ...
                true;

        end

    end


    %% ------------------------------------------------------------
    % Low-rate status mirror
    % ------------------------------------------------------------

    if mod(S.total_frames,500) == 0

        publishStatus(S);

    end


catch ME

    S.callback_errors = ...
        S.callback_errors + 1;


    fprintf( ...
        2, ...
        '[DIRECT ROS CAPTURE ERROR] %s\n', ...
        ME.message);


    publishStatus(S);

end

end


%% =================================================================
% INITIAL STATE
% =================================================================

function S = initState()

% Normal cycle ~= 1280 samples.
S.MAX_SAMPLES = 6000;

S.RAW_WIDTH = 23;


S.raw = ...
    zeros( ...
        S.MAX_SAMPLES, ...
        S.RAW_WIDTH);


S.n = 0;

S.overflow = false;


S.active_id = ...
    uint32(0);


S.active_start_us = 0;


S.last_done_id = ...
    uint32(0);


%% ---------------------------------------------------------------
% Completed cycles
% ---------------------------------------------------------------

S.completed = ...
    cell(1,64);


S.completed_n = 0;


%% ---------------------------------------------------------------
% Lifecycle
% ---------------------------------------------------------------

S.startup_initialized = false;

S.startup_guard = false;

S.startup_guard_id = ...
    uint32(0);


S.aborted_cycles = 0;

S.partial_discarded = 0;


%% ---------------------------------------------------------------
% Source continuity
% ---------------------------------------------------------------

S.have_prev = false;

S.prev_ts = 0;


S.total_frames = 0;

S.max_dt_ms = 0;

S.gaps20 = 0;

S.missed = 0;

S.duplicate = 0;

S.backward = 0;

S.callback_errors = 0;


%% ---------------------------------------------------------------
% Flush
% ---------------------------------------------------------------

S.flushed_cycles = 0;

S.flush_errors = 0;

end


%% =================================================================
% RESET CURRENT CYCLE
% =================================================================

function S = resetCurrentCycle(S)

S.n = 0;

S.overflow = false;


S.active_id = ...
    uint32(0);


S.active_start_us = 0;

end


%% =================================================================
% QUEUE COMPLETED CYCLE IN RAM
% =================================================================

function S = queueCompletedCycle(S, finish_us)

if S.active_id == uint32(0) || ...
   S.n <= 0

    S = ...
        resetCurrentCycle(S);

    return;

end


C = struct;


C.cycle_id = ...
    double(S.active_id);


C.start_us = ...
    double(S.active_start_us);


C.finish_us = ...
    double(finish_us);


C.overflow = ...
    logical(S.overflow);


C.raw = ...
    S.raw(1:S.n,:);


S.completed_n = ...
    S.completed_n + 1;


S.completed{S.completed_n} = ...
    C;


S = ...
    resetCurrentCycle(S);

end


%% =================================================================
% RAW ROS FRAME -> 23 NUMERIC COLUMNS
% =================================================================

function row = rawFrame23(msg, ts)

row = ...
    zeros(1,23);


% timestamp_us
row(1) = ts;


% q command
row(2) = double(msg.q1_cmd_rad);
row(3) = double(msg.q2_cmd_rad);
row(4) = double(msg.q3_cmd_rad);


% q actual
row(5) = double(msg.joint_angle_1_rad);
row(6) = double(msg.joint_angle_2_rad);
row(7) = double(msg.joint_angle_3_rad);


% trajectory
row(8)  = double(msg.trajectory_index);
row(9)  = double(msg.trajectory_time_s);
row(10) = double(msg.trajectory_state);


% lifecycle
row(11) = double(msg.cycle_active);
row(12) = double(msg.cycle_state);
row(13) = double(msg.motion_active);


% move
row(14) = double(msg.move_id);
row(15) = double(msg.move_done_id);
row(16) = double(msg.move_step_id);
row(17) = double(msg.move_start_us);
row(18) = double(msg.move_finish_us);


% robot
row(19) = double(msg.robot_state);


% cycle
row(20) = double(msg.cycle_id);
row(21) = double(msg.cycle_done_id);
row(22) = double(msg.cycle_start_us);
row(23) = double(msg.cycle_finish_us);

end


function D = rawCycleTo47(R)
% =================================================================
% RAW RAM -> EXISTING 47-COLUMN INTERNAL FORMAT
%
% IMPORTANT:
%
% ROS DigitalTwinState actual encoder fields are PHYSICAL channels:
%
%   R(:,5) = CH1
%   R(:,6) = CH2
%   R(:,7) = CH3
%
% Robot Delta mathematical joint order is:
%
%   q1_actual = -CH3
%   q2_actual = -CH1
%   q3_actual = -CH2
%
% This is the SAME mapping used by:
%
%   Robot_State_Processing
%       -> Map_Encoder_to_MathJoint
%
% Command q1/q2/q3 are already in mathematical Delta order.
%
% Executed only after Simulink STOP.
% =================================================================

N = size(R,1);

D = zeros(N,47);


for k = 1:N

    %% ------------------------------------------------------------
    % STM32 authoritative timestamp
    % ------------------------------------------------------------

    ts = R(k,1);


    %% ------------------------------------------------------------
    % COMMAND
    %
    % Already mathematical Delta order:
    % q1, q2, q3
    % ------------------------------------------------------------

    qcmd = R(k,2:4);


    %% ------------------------------------------------------------
    % ACTUAL ENCODER - RAW PHYSICAL CHANNELS
    % ------------------------------------------------------------

    ch1 = R(k,5);
    ch2 = R(k,6);
    ch3 = R(k,7);


    %% ------------------------------------------------------------
    % MAP PHYSICAL CHANNEL -> MATHEMATICAL DELTA JOINT
    %
    % CH1 <- theta2
    % CH2 <- theta3
    % CH3 <- theta1
    %
    % Encoder sign is opposite to mathematical joint convention.
    % ------------------------------------------------------------

    qact = [ ...
        -ch3, ...   % q1_actual
        -ch1, ...   % q2_actual
        -ch2  ...   % q3_actual
        ];


    %% ------------------------------------------------------------
    % FORWARD KINEMATICS
    % ------------------------------------------------------------

    [xyzcmd, ok1] = deltaFK(qcmd);

    [xyzact, ok2] = deltaFK(qact);


    if ~ok1
        xyzcmd = [NaN NaN NaN];
    end


    if ~ok2
        xyzact = [NaN NaN NaN];
    end


    %% ------------------------------------------------------------
    % TRACKING ERROR
    %
    % Same convention as Tracking_Error Simulink block:
    %
    %       command - actual
    % ------------------------------------------------------------

    eq = qcmd - qact;

    exyz = xyzcmd - xyzact;


    %% ------------------------------------------------------------
    % EXISTING 47-COLUMN INTERNAL BUFFER
    % ------------------------------------------------------------

    % synchronized timestamp [s]
    D(k,1) = ts * 1e-6;


    % q command
    D(k,2:4) = qcmd;


    % q actual - NOW CORRECT MATHEMATICAL ORDER
    D(k,5:7) = qact;


    % Cartesian command
    D(k,8:10) = xyzcmd;


    % Cartesian actual
    D(k,11:13) = xyzact;


    % joint tracking error
    D(k,14:16) = eq;


    % Cartesian tracking error
    D(k,17:19) = exyz;


    % norms
    D(k,20) = norm(eq);

    D(k,21) = norm(exyz);


    % Columns 22:33 remain zero intentionally.


    %% ------------------------------------------------------------
    % Metadata
    % ------------------------------------------------------------

    D(k,34) = k;

    D(k,35) = R(k,8);     % trajectory_index

    D(k,36) = R(k,9);     % trajectory_time_s

    D(k,37) = R(k,10);    % trajectory_state

    D(k,38) = R(k,11);    % cycle_active

    D(k,39) = R(k,12);    % cycle_state

    D(k,40) = R(k,13);    % motion_active

    D(k,41) = R(k,14);    % move_id

    D(k,42) = R(k,15);    % move_done_id

    D(k,43) = R(k,16);    % move_step_id

    D(k,44) = R(k,17);    % move_start_us

    D(k,45) = R(k,18);    % move_finish_us

    D(k,46) = R(k,19);    % robot_state


    % Same ROS DigitalTwinState frame.
    D(k,47) = 0;

end

end

%% =================================================================
% DELTA FORWARD KINEMATICS
% =================================================================

function [xyz, valid] = deltaFK(q)

Wb = 94;
Up = 37.5;
L  = 180.28;
l  = 382;
h  = 32;


sqrt3 = sqrt(3);


q1 = q(1);
q2 = q(2);
q3 = q(3);


x1 = 0;

y1 = ...
    -Wb - L*cos(q1) + Up;

z1 = ...
    h + L*sin(q1);


Sp = ...
    sqrt3 * Up;


Wp = ...
    Up / 2;


x2 = ...
    sqrt3/2 * ...
    (Wb + L*cos(q2)) - ...
    Sp/2;


y2 = ...
    0.5 * ...
    (Wb + L*cos(q2)) - ...
    Wp;


z2 = ...
    h + L*sin(q2);


x3 = ...
    -sqrt3/2 * ...
    (Wb + L*cos(q3)) + ...
    Sp/2;


y3 = ...
    0.5 * ...
    (Wb + L*cos(q3)) - ...
    Wp;


z3 = ...
    h + L*sin(q3);


a1 = 2*(x1-x2);
b1 = 2*(y1-y2);
c1 = 2*(z1-z2);

a2 = 2*(x1-x3);
b2 = 2*(y1-y3);
c2 = 2*(z1-z3);


d1 = ...
    (x1^2+y1^2+z1^2) - ...
    (x2^2+y2^2+z2^2);


d2 = ...
    (x1^2+y1^2+z1^2) - ...
    (x3^2+y3^2+z3^2);


Delta = ...
    a1*b2 - ...
    a2*b1;


xyz = ...
    [NaN NaN NaN];


valid = false;


if abs(Delta) < 1e-12
    return;
end


f1 = ...
    (d1*b2-d2*b1) / Delta;


f2 = ...
    -(c1*b2-c2*b1) / Delta;


f3 = ...
    (a1*d2-a2*d1) / Delta;


f4 = ...
    -(a1*c2-a2*c1) / Delta;


A = ...
    f2^2 + ...
    f4^2 + ...
    1;


B = ...
    2*f2*(f1-x1) + ...
    2*f4*(f3-y1) - ...
    2*z1;


C = ...
    (f1-x1)^2 + ...
    (f3-y1)^2 + ...
    z1^2 - ...
    l^2;


disc = ...
    B^2 - ...
    4*A*C;


if disc < 0
    return;
end


za = ...
    (-B+sqrt(disc)) / ...
    (2*A);


zb = ...
    (-B-sqrt(disc)) / ...
    (2*A);


if za < 0 && zb < 0

    Z = ...
        min(za,zb);

elseif za < 0

    Z = za;

else

    Z = zb;

end


X = ...
    f1 + ...
    f2*Z;


Y = ...
    f3 + ...
    f4*Z;


xyz = ...
    [X Y Z];


valid = ...
    all(isfinite(xyz));

end


%% =================================================================
% STATUS MIRROR
% =================================================================

function publishStatus(S)

st = struct( ...
    'total_frames',S.total_frames, ...
    'max_source_dt_ms',S.max_dt_ms, ...
    'gaps_over_20ms',S.gaps20, ...
    'missed_estimate',S.missed, ...
    'duplicate',S.duplicate, ...
    'backward',S.backward, ...
    'callback_errors',S.callback_errors, ...
    'active_cycle',double(S.active_id), ...
    'current_cycle_samples',double(S.n), ...
    'cycles_in_ram',double(S.completed_n), ...
    'aborted_cycles',double(S.aborted_cycles), ...
    'partial_discarded',double(S.partial_discarded), ...
    'overflow',logical(S.overflow), ...
    'startup_guard',logical(S.startup_guard), ...
    'flushed_cycles',double(S.flushed_cycles), ...
    'flush_errors',double(S.flush_errors));


try

    assignin( ...
        'base', ...
        'AI_ROS_CSV_Status', ...
        st);

catch
end

end


%% =================================================================
% PRINT STATUS
% =================================================================

function printStatus(S)

fprintf('\n');
fprintf('========== DIRECT ROS RAM STATUS ==========\n');


fprintf( ...
    'Total frames       : %d\n', ...
    S.total_frames);


fprintf( ...
    'Max source dt      : %.3f ms\n', ...
    S.max_dt_ms);


fprintf( ...
    'Gaps >20 ms        : %d\n', ...
    S.gaps20);


fprintf( ...
    'Missed estimated   : %d\n', ...
    S.missed);


fprintf( ...
    'Duplicate          : %d\n', ...
    S.duplicate);


fprintf( ...
    'Backward           : %d\n', ...
    S.backward);


fprintf( ...
    'Callback errors    : %d\n', ...
    S.callback_errors);


fprintf( ...
    'Active cycle       : %u\n', ...
    S.active_id);


fprintf( ...
    'Current samples    : %d\n', ...
    S.n);


fprintf( ...
    'Cycles in RAM      : %d\n', ...
    S.completed_n);


fprintf( ...
    'Aborted cycles     : %d\n', ...
    S.aborted_cycles);


fprintf( ...
    'Partial discarded  : %d\n', ...
    S.partial_discarded);


fprintf( ...
    'Overflow           : %d\n', ...
    S.overflow);


fprintf( ...
    'Startup guard      : %d\n', ...
    S.startup_guard);


fprintf( ...
    'Flushed cycles     : %d\n', ...
    S.flushed_cycles);


fprintf( ...
    'Flush errors       : %d\n', ...
    S.flush_errors);


fprintf('===========================================\n');


publishStatus(S);

end