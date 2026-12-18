function ok = AI_LAUNCH_BACKGROUND_TRAINING()
% AI_LAUNCH_BACKGROUND_TRAINING
%
% Launch AI_BACKGROUND_TRAIN_PROCESS in a SEPARATE MATLAB process.
%
% Design requirements:
%   - Current Simulink model must continue running.
%   - Training failure must NOT terminate Simulink.
%   - Physical AI correction is NOT enabled here.
%   - Windows paths containing spaces are supported.
%   - Child MATLAB receives project MATLAB folder on its path.
%
% Return:
%   ok = true  -> operating system accepted the background launch
%   ok = false -> launch was skipped or failed
%
% IMPORTANT:
%   ok=true does NOT mean training itself succeeded.
%   Training runs asynchronously in another MATLAB process.
%
% ========================================================================

ok = false;


%% ========================================================================
% 1. CONFIGURATION
% ========================================================================

try

    cfg = AI_CONTINUOUS_CONFIG();

catch ME

    warning( ...
        'RobotDelta:AI:ConfigFailed', ...
        'Cannot load AI_CONTINUOUS_CONFIG: %s', ...
        ME.message);

    return;

end


%% ========================================================================
% 2. EXTERNAL PROCESS MUST BE ENABLED
% ========================================================================

if ~isfield(cfg,'useExternalMatlabProcess')

    warning( ...
        'RobotDelta:AI:MissingConfig', ...
        'Config field useExternalMatlabProcess is missing.');

    return;

end


if ~logical(cfg.useExternalMatlabProcess)

    fprintf( ...
        'Background TCN training : external MATLAB process disabled.\n');

    return;

end


%% ========================================================================
% 3. SAFETY CHECK
%
% Training may run in background, but physical correction MUST remain OFF.
% ========================================================================

if isfield(cfg,'physicalCorrectionEnable')

    if logical(cfg.physicalCorrectionEnable)

        warning( ...
            'RobotDelta:AI:PhysicalCorrectionEnabled', ...
            ['Background training launch blocked because ' ...
             'physicalCorrectionEnable is TRUE.']);

        return;

    end

end


%% ========================================================================
% 4. PROJECT / MATLAB FOLDERS
% ========================================================================

if ~isfield(cfg,'projectDir')

    warning( ...
        'RobotDelta:AI:MissingProjectDir', ...
        'Config field projectDir is missing.');

    return;

end


projectDir = char(cfg.projectDir);

matlabDir = fileparts( ...
    mfilename('fullpath'));


if ~isfolder(projectDir)

    warning( ...
        'RobotDelta:AI:ProjectDirMissing', ...
        'Project directory does not exist: %s', ...
        projectDir);

    return;

end


if ~isfolder(matlabDir)

    warning( ...
        'RobotDelta:AI:MatlabDirMissing', ...
        'MATLAB helper directory does not exist: %s', ...
        matlabDir);

    return;

end


%% ========================================================================
% 5. BACKGROUND TRAIN SCRIPT MUST EXIST
% ========================================================================

trainProcessFile = fullfile( ...
    matlabDir, ...
    'AI_BACKGROUND_TRAIN_PROCESS.m');


if ~isfile(trainProcessFile)

    warning( ...
        'RobotDelta:AI:TrainProcessMissing', ...
        'AI_BACKGROUND_TRAIN_PROCESS.m not found: %s', ...
        trainProcessFile);

    return;

end


%% ========================================================================
% 6. MATLAB EXECUTABLE
% ========================================================================

if ispc

    matlabExe = fullfile( ...
        matlabroot, ...
        'bin', ...
        'matlab.exe');

else

    matlabExe = fullfile( ...
        matlabroot, ...
        'bin', ...
        'matlab');

end


if ~isfile(matlabExe)

    warning( ...
        'RobotDelta:AI:MatlabExeMissing', ...
        'MATLAB executable not found: %s', ...
        matlabExe);

    return;

end


%% ========================================================================
% 7. ESCAPE MATLAB SINGLE-QUOTED PATHS
%
% Example:
%   C:\abc\John's Folder
%
% becomes:
%   C:\abc\John''s Folder
%
% Using string replace avoids the malformed strrep() expression that caused
% the previous line-41 syntax error.
% ========================================================================

projectDirEsc = char( ...
    replace( ...
        string(projectDir), ...
        "'", ...
        "''"));


matlabDirEsc = char( ...
    replace( ...
        string(matlabDir), ...
        "'", ...
        "''"));


%% ========================================================================
% 8. CHILD MATLAB BATCH COMMAND
%
% No double quotes are used inside this MATLAB expression.
% Therefore the whole expression can safely be enclosed in the Windows
% command-line double quotes used by -batch.
%
% The child process:
%   1. cd to project directory
%   2. adds MATLAB helper directory
%   3. runs AI_BACKGROUND_TRAIN_PROCESS
%   4. exits 0 on success
%   5. prints complete error and exits 1 on failure
% ========================================================================

batchCmd = sprintf( ...
    [ ...
    'try; ' ...
    'cd(''%s''); ' ...
    'addpath(''%s''); ' ...
    'rehash toolboxcache; ' ...
    'AI_BACKGROUND_TRAIN_PROCESS; ' ...
    'exit(0); ' ...
    'catch ME; ' ...
    'disp(getReport(ME,''extended'',''hyperlinks'',''off'')); ' ...
    'exit(1); ' ...
    'end;' ...
    ], ...
    projectDirEsc, ...
    matlabDirEsc);


%% ========================================================================
% 9. OPERATING SYSTEM COMMAND
%
% Windows:
%   START /B returns control immediately to current MATLAB/Simulink.
%
% Linux:
%   nohup + '&' performs equivalent asynchronous launch.
% ========================================================================

if ispc

    cmd = sprintf( ...
        'start "" /B "%s" -batch "%s"', ...
        matlabExe, ...
        batchCmd);

else

    % batchCmd contains no double quotes.
    cmd = sprintf( ...
        'nohup "%s" -batch "%s" >/dev/null 2>&1 &', ...
        matlabExe, ...
        batchCmd);

end


%% ========================================================================
% 10. LAUNCH
%
% CRITICAL:
% Any launcher/system error is caught here.
% It must NEVER propagate into AI_CYCLE_COMMIT and terminate Simulink.
% ========================================================================

try

    [status,cmdout] = system(cmd);


    if status == 0

        ok = true;

        fprintf( ...
            'Background TCN training : external MATLAB process launched.\n');

    else

        ok = false;

        warning( ...
            'RobotDelta:AI:BackgroundLaunchFailed', ...
            ['Background MATLAB launch returned status %d.' newline ...
             'Command output:' newline ...
             '%s'], ...
            status, ...
            cmdout);

    end


catch ME

    ok = false;

    warning( ...
        'RobotDelta:AI:BackgroundLaunchException', ...
        ['Background training launch failed, but Simulink will continue.' ...
         newline ...
         '%s'], ...
        ME.message);

end


end