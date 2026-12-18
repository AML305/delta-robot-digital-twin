function FIX_AND_RUN_ROS2GENMSG_DELTA()
% Permanent fix for MATLAB R2025a ros2genmsg Windows toolchain mismatch.
% Loads VS2019 x64 environment, pins Windows SDK 10.0.19041.0,
% verifies required compiler/SDK files, cleans stale build output,
% and runs ros2genmsg on the folder given by env ROBOTDELTA_MSG_ROOT
% (default: <repo>/ros2_ws/src, which contains delta_msgs).

clc;

SRC_ROOT = string(getenv("ROBOTDELTA_MSG_ROOT"));
if strlength(SRC_ROOT)==0
    SRC_ROOT = string(fullfile(fileparts(mfilename("fullpath")),"..","..","..","ros2_ws","src"));
end
SDK_VER  = "10.0.19041.0";

fprintf('\n============================================================\n');
fprintf('ROS2GENMSG WINDOWS TOOLCHAIN FIX - ROBOT DELTA\n');
fprintf('============================================================\n');
fprintf('Message root : %s\n', SRC_ROOT);
fprintf('SDK version  : %s\n', SDK_VER);
fprintf('MATLAB       : %s\n', version);
fprintf('============================================================\n\n');

assert(isfolder(SRC_ROOT), ...
    'Message root does not exist: %s', SRC_ROOT);
assert(isfolder(fullfile(SRC_ROOT,"delta_msgs")), ...
    'delta_msgs package not found under: %s', SRC_ROOT);

%% 1) Locate VS2019
pf86 = getenv('ProgramFiles(x86)');
assert(~isempty(pf86), 'ProgramFiles(x86) environment variable is empty.');

vswhere = fullfile(pf86,'Microsoft Visual Studio','Installer','vswhere.exe');
assert(isfile(vswhere), 'vswhere.exe not found: %s', vswhere);

cmd = sprintf('"%s" -version "[16.0,17.0)" -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath', ...
    vswhere);
[status, vsPath] = system(cmd);
vsPath = strtrim(vsPath);
assert(status == 0 && ~isempty(vsPath), ...
    'Visual Studio 2019 with C++ x64 tools was not found.');

fprintf('VS2019       : %s\n', vsPath);

vcvarsall = fullfile(vsPath,'VC','Auxiliary','Build','vcvarsall.bat');
assert(isfile(vcvarsall), 'vcvarsall.bat not found: %s', vcvarsall);

%% 2) Verify SDK 10.0.19041.0
sdkRoot = fullfile(pf86,'Windows Kits','10');

ucrtLib = fullfile(sdkRoot,'Lib',SDK_VER,'ucrt','x64','ucrtd.lib');
umLib   = fullfile(sdkRoot,'Lib',SDK_VER,'um','x64','kernel32.lib');
stdlibH = fullfile(sdkRoot,'Include',SDK_VER,'ucrt','stdlib.h');
stringH = fullfile(sdkRoot,'Include',SDK_VER,'ucrt','string.h');

assert(isfile(ucrtLib), 'Missing Windows SDK library: %s', ucrtLib);
assert(isfile(umLib),   'Missing Windows SDK library: %s', umLib);
assert(isfile(stdlibH), 'Missing Windows SDK header: %s', stdlibH);
assert(isfile(stringH), 'Missing Windows SDK header: %s', stringH);

fprintf('SDK root     : %s\n', sdkRoot);
fprintf('ucrtd.lib    : PASS\n');
fprintf('kernel32.lib : PASS\n');
fprintf('stdlib.h     : PASS\n');
fprintf('string.h     : PASS\n');

%% 3) Import VS2019 x64 environment using the exact SDK version
cmd = sprintf('cmd.exe /d /s /c ""%s" x64 %s >nul && set"', ...
    vcvarsall, SDK_VER);
[status, envText] = system(cmd);
assert(status == 0, 'vcvarsall failed.');

lines = regexp(envText, '\r?\n', 'split');
imported = 0;

for k = 1:numel(lines)
    line = lines{k};
    if isempty(line) || startsWith(line,'=')
        continue;
    end

    eq = strfind(line,'=');
    if isempty(eq)
        continue;
    end

    pos = eq(1);
    name = strtrim(line(1:pos-1));
    value = line(pos+1:end);

    if isempty(name)
        continue;
    end

    setenv(name,value);
    imported = imported + 1;
end

fprintf('Imported VS environment variables: %d\n', imported);

%% 4) Pin one coherent Windows SDK
setenv('WindowsSdkDir', [char(sdkRoot) filesep]);
setenv('WindowsSDKVersion', [char(SDK_VER) filesep]);
setenv('UniversalCRTSdkDir', [char(sdkRoot) filesep]);
setenv('UCRTVersion', char(SDK_VER));

incRequired = strjoin({ ...
    char(fullfile(sdkRoot,'Include',SDK_VER,'ucrt')), ...
    char(fullfile(sdkRoot,'Include',SDK_VER,'shared')), ...
    char(fullfile(sdkRoot,'Include',SDK_VER,'um')), ...
    char(fullfile(sdkRoot,'Include',SDK_VER,'winrt'))}, ';');

libRequired = strjoin({ ...
    char(fullfile(sdkRoot,'Lib',SDK_VER,'ucrt','x64')), ...
    char(fullfile(sdkRoot,'Lib',SDK_VER,'um','x64'))}, ';');

setenv('INCLUDE', [incRequired ';' getenv('INCLUDE')]);
setenv('LIB',     [libRequired ';' getenv('LIB')]);

fprintf('\nPinned environment:\n');
fprintf('WindowsSdkDir      = %s\n', getenv('WindowsSdkDir'));
fprintf('WindowsSDKVersion  = %s\n', getenv('WindowsSDKVersion'));
fprintf('UCRTVersion        = %s\n', getenv('UCRTVersion'));

%% 5) Verify compiler/linker visibility
fprintf('\nCompiler/linker visibility:\n');

[stCl, outCl] = system('where cl.exe');
fprintf('%s', outCl);
assert(stCl == 0, 'cl.exe is not visible in PATH.');

[stLink, outLink] = system('where link.exe');
fprintf('%s', outLink);
assert(stLink == 0, 'link.exe is not visible in PATH.');

fprintf('\nSelected MATLAB C++ compiler:\n');
cfg = mex.getCompilerConfigurations('C++','Selected');

if isempty(cfg)
    warning(['MATLAB does not currently report a selected C++ MEX compiler. ' ...
             'If ros2genmsg still fails, run: mex -setup C++']);
else
    fprintf('Name    : %s\n', cfg.Name);
    fprintf('Version : %s\n', cfg.Version);
end

%% 6) Clean stale ros2genmsg build
genDir = fullfile(SRC_ROOT,'matlab_msg_gen');

if isfolder(genDir)
    fprintf('\nRemoving stale generated folder:\n  %s\n', genDir);
    rmdir(genDir,'s');
end

rehash toolboxcache;

%% 7) Run ros2genmsg
fprintf('\n============================================================\n');
fprintf('RUNNING ros2genmsg\n');
fprintf('============================================================\n\n');

try
    ros2genmsg(SRC_ROOT);

catch ME
    fprintf(2,'\n============================================================\n');
    fprintf(2,'ros2genmsg FAILED\n');
    fprintf(2,'============================================================\n');
    fprintf(2,'%s\n', getReport(ME,'extended','hyperlinks','off'));

    fprintf(2,'\nSearching newest colcon stdout_stderr.log...\n');

    logRoot = fullfile(SRC_ROOT,'matlab_msg_gen','win64','log');

    if isfolder(logRoot)
        logs = dir(fullfile(logRoot,'**','stdout_stderr.log'));

        if ~isempty(logs)
            [~,idx] = max([logs.datenum]);
            logFile = fullfile(logs(idx).folder,logs(idx).name);

            fprintf(2,'Newest build log:\n  %s\n\n',logFile);

            try
                txt = fileread(logFile);
                fprintf(2,'%s\n',txt);
            catch
            end
        else
            fprintf(2,'No stdout_stderr.log found under %s\n',logRoot);
        end
    end

    rethrow(ME);
end

fprintf('\n============================================================\n');
fprintf('ROS2GENMSG COMPLETED\n');
fprintf('============================================================\n');
fprintf('Run the addpath/savepath commands printed by ros2genmsg,\n');
fprintf('then run VERIFY_MATLAB_CYCLE_MESSAGE.\n');
fprintf('============================================================\n');

end
