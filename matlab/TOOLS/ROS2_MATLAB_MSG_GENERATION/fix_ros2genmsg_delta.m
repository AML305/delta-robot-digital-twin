%% FIX_ROS2GENMSG_DELTA
% Definitive environment repair for MATLAB R2025a ros2genmsg on this PC.
% Root cause addressed:
%   - mixed Windows SDK/UCRT versions in INCLUDE/LIB
%   - missing standard headers such as string.h / stdlib.h
%   - linker cannot find ucrtd.lib
%
% Target toolchain on this machine:
%   Visual Studio 2019 Community
%   MSVC 14.29.30133
%   Windows SDK 10.0.19041.0
%
% Current custom-message root:
%   env ROBOTDELTA_MSG_ROOT (default: <repo>/ros2_ws/src)

clearvars;
clc;
bdclose('all');

%% ------------------------------------------------------------------------
% 1) FIXED PATHS FOR THE KNOWN-GOOD TOOLCHAIN
%% ------------------------------------------------------------------------
msgRoot = string(getenv("ROBOTDELTA_MSG_ROOT"));
if strlength(msgRoot)==0
    msgRoot = string(fullfile(fileparts(mfilename("fullpath")),"..","..","..","ros2_ws","src"));
end

genRoot = fullfile(msgRoot, "matlab_msg_gen");

sdkRoot = "C:\Program Files (x86)\Windows Kits\10";
sdkVer  = "10.0.19041.0";

vsTools = "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Tools\MSVC\14.29.30133";

%% ------------------------------------------------------------------------
% 2) BUILD CONSISTENT INCLUDE / LIB / PATH SETS
%% ------------------------------------------------------------------------
vsInclude      = fullfile(vsTools, "include");
vsAtlInclude   = fullfile(vsTools, "ATLMFC", "include");

sdkIncludeUcrt = fullfile(sdkRoot, "Include", sdkVer, "ucrt");
sdkIncludeShr  = fullfile(sdkRoot, "Include", sdkVer, "shared");
sdkIncludeUm   = fullfile(sdkRoot, "Include", sdkVer, "um");
sdkIncludeWin  = fullfile(sdkRoot, "Include", sdkVer, "winrt");
sdkIncludeCpp  = fullfile(sdkRoot, "Include", sdkVer, "cppwinrt");

vsLib64        = fullfile(vsTools, "lib", "x64");
vsAtlLib64     = fullfile(vsTools, "ATLMFC", "lib", "x64");
sdkLibUcrt64   = fullfile(sdkRoot, "Lib", sdkVer, "ucrt", "x64");
sdkLibUm64     = fullfile(sdkRoot, "Lib", sdkVer, "um", "x64");

vsBin64        = fullfile(vsTools, "bin", "Hostx86", "x64");
sdkBin64       = fullfile(sdkRoot, "bin", sdkVer, "x64");
sdkBin86       = fullfile(sdkRoot, "bin", sdkVer, "x86");

%% ------------------------------------------------------------------------
% 3) VERIFY THE REQUIRED FILES REALLY EXIST BEFORE TOUCHING THE BUILD
%% ------------------------------------------------------------------------
requiredFiles = [ ...
    fullfile(vsBin64, "cl.exe")
    fullfile(vsInclude, "vector")
    fullfile(sdkIncludeUcrt, "string.h")
    fullfile(sdkIncludeUcrt, "stdlib.h")
    fullfile(sdkLibUcrt64, "ucrt.lib")
    fullfile(sdkLibUcrt64, "ucrtd.lib")
    fullfile(sdkLibUm64, "kernel32.lib")
    fullfile(msgRoot, "delta_msgs", "msg", "DigitalTwinState.msg")
    ];

fprintf('=== VERIFY REQUIRED TOOLCHAIN FILES ===\n');
for k = 1:numel(requiredFiles)
    ok = isfile(requiredFiles(k));
    fprintf('%d  %s\n', ok, requiredFiles(k));
    if ~ok
        error("Missing required file: %s", requiredFiles(k));
    end
end

%% ------------------------------------------------------------------------
% 4) FORCE ONE CONSISTENT WINDOWS SDK VERSION
%% ------------------------------------------------------------------------
includeList = [ ...
    vsAtlInclude
    vsInclude
    sdkIncludeUcrt
    sdkIncludeShr
    sdkIncludeUm
    sdkIncludeWin
    sdkIncludeCpp
    ];

libList = [ ...
    vsAtlLib64
    vsLib64
    sdkLibUcrt64
    sdkLibUm64
    ];

setenv('INCLUDE', char(strjoin(includeList, ';')));
setenv('LIB',     char(strjoin(libList, ';')));

% Keep the rest of the user's PATH, but force the correct compiler/SDK tools first.
oldPath = string(getenv('PATH'));
pathPrefix = strjoin([vsBin64, sdkBin64, sdkBin86], ';');
setenv('PATH', char(pathPrefix + ";" + oldPath));

% Make vcvars/CMake agree on the same SDK version.
setenv('WindowsSdkDir',          char(sdkRoot + "\\"));
setenv('WindowsSDKVersion',      char(sdkVer + "\\"));
setenv('WindowsSDKLibVersion',   char(sdkVer + "\\"));
setenv('WindowsSdkVerBinPath',   char(fullfile(sdkRoot,"bin",sdkVer) + "\\"));
setenv('WindowsSdkBinPath',      char(fullfile(sdkRoot,"bin") + "\\"));
setenv('UniversalCRTSdkDir',     char(sdkRoot + "\\"));
setenv('UCRTVersion',            char(sdkVer));
setenv('VCToolsInstallDir',      char(vsTools + "\\"));
setenv('VCToolsVersion',         '14.29.30133');

fprintf('\n=== SDK ENVIRONMENT FORCED ===\n');
fprintf('UCRTVersion       = %s\n', getenv('UCRTVersion'));
fprintf('WindowsSDKVersion = %s\n', getenv('WindowsSDKVersion'));
fprintf('INCLUDE = %s\n', getenv('INCLUDE'));
fprintf('LIB     = %s\n', getenv('LIB'));

%% ------------------------------------------------------------------------
% 5) COMPILER SMOKE TEST BEFORE ros2genmsg
%    This catches string.h / stdlib.h / ucrt.lib problems immediately.
%% ------------------------------------------------------------------------
testDir = fullfile(tempdir, 'robotdelta_ros2genmsg_toolchain_test');
if isfolder(testDir)
    rmdir(testDir, 's');
end
mkdir(testDir);

cFile   = fullfile(testDir, 'sdk_test.c');
objFile = fullfile(testDir, 'sdk_test.obj');
exeFile = fullfile(testDir, 'sdk_test.exe');
clExe   = fullfile(vsBin64, 'cl.exe');

fid = fopen(cFile, 'w');
assert(fid ~= -1, 'Cannot create compiler smoke-test source file.');
fprintf(fid, '#include <stdio.h>\n');
fprintf(fid, '#include <stdlib.h>\n');
fprintf(fid, '#include <string.h>\n');
fprintf(fid, 'int main(void){char s[8]="OK"; printf("%%s\\n",s); return 0;}\n');
fclose(fid);

compileCmd = sprintf('"%s" /nologo /MD "%s" /Fo:"%s" /Fe:"%s"', ...
    clExe, cFile, objFile, exeFile);

fprintf('\n=== MSVC + WINDOWS SDK SMOKE TEST ===\n');
[status, out] = system(compileCmd);
disp(out);

if status ~= 0 || ~isfile(exeFile)
    error(['Toolchain smoke test FAILED. ros2genmsg is not being run because ' ...
           'the Windows SDK/MSVC environment is still invalid.']);
end

[runStatus, runOut] = system(sprintf('"%s"', exeFile));
fprintf('Executable result: %s\n', strtrim(runOut));
if runStatus ~= 0
    error('Compiled smoke-test executable failed to run.');
end

fprintf('Toolchain smoke test: PASS\n');

%% ------------------------------------------------------------------------
% 6) REMOVE ALL STALE GENERATED ROS BUILD ARTIFACTS
%% ------------------------------------------------------------------------
if isfolder(genRoot)
    fprintf('\nRemoving stale generated folder:\n%s\n', genRoot);
    rmdir(genRoot, 's');
end

assert(~isfolder(genRoot), 'Could not remove old matlab_msg_gen folder.');

%% ------------------------------------------------------------------------
% 7) REGENERATE THE CUSTOM ROS 2 MESSAGE PACKAGE FROM SCRATCH
%% ------------------------------------------------------------------------
fprintf('\n=== RUN ros2genmsg FROM A CLEAN STATE ===\n');
cd(tempdir);
ros2genmsg(msgRoot);

%% ------------------------------------------------------------------------
% 8) PUT THE NEW GENERATED MATLAB MESSAGE DEFINITIONS FIRST ON PATH
%% ------------------------------------------------------------------------
newMsgPath = fullfile(msgRoot, 'matlab_msg_gen', 'win64', 'install', 'm');

if ~isfolder(newMsgPath)
    error("ros2genmsg returned, but generated MATLAB path was not found: %s", newMsgPath);
end

% Remove the old RobotDelta custom-message path if it was saved previously,
% so MATLAB cannot accidentally load an older delta_msgs definition first.
oldMsgPath = string(getenv("ROBOTDELTA_OLD_MSG_PATH")); % optional: previously saved message path to remove
if contains(path, oldMsgPath, 'IgnoreCase', true)
    rmpath(oldMsgPath);
end

addpath(newMsgPath, '-begin');
savepath;
rehash toolboxcache;

%% ------------------------------------------------------------------------
% 9) FINAL FUNCTIONAL CHECK: MATLAB MUST SEE THE NEW FIELDS
%% ------------------------------------------------------------------------
msg = ros2message('delta_msgs/DigitalTwinState');

requiredFields = { ...
    'cycle_active', ...
    'cycle_state', ...
    'motion_active', ...
    'move_id', ...
    'move_done_id', ...
    'move_step_id', ...
    'move_start_us', ...
    'move_finish_us' ...
    };

ok = all(isfield(msg, requiredFields));

fprintf('\n=== DIGITAL TWIN MESSAGE CHECK ===\n');
disp(fieldnames(msg));
fprintf('All Move Lifecycle fields present = %d\n', ok);

if ~ok
    error(['ros2genmsg completed, but MATLAB is still resolving an old ' ...
           'delta_msgs/DigitalTwinState definition.']);
end

fprintf('\n============================================================\n');
fprintf('ROS2 CUSTOM MESSAGE REGENERATION: PASS\n');
fprintf('MATLAB now sees the new DigitalTwinState definition.\n');
fprintf('============================================================\n');
