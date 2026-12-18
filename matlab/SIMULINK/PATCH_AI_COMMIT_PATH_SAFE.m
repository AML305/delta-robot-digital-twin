%% PATCH_AI_COMMIT_PATH_SAFE.m
% ================================================================
% DELTA ROBOT - REMOVE OLD TCN/ARCHIVE FUNCTION COLLISION
%
% Why this patch exists:
%   The Simulink model only calls the external function AI_CYCLE_COMMIT.
%   If MATLAB has several AI_CYCLE_COMMIT.m files on its path, the wrong
%   legacy function can run (AI_CYCLE_ARCHIVE / background TCN training).
%
% This patch:
%   1) Uses the current model folder as the authoritative source.
%   2) Verifies that modelFolder\AI_CYCLE_COMMIT.m is the NEW 20-column
%      CSV exporter containing cycle_time_s and move_time_s.
%   3) Creates a UNIQUE function:
%           AI_CYCLE_COMMIT_CSV20.m
%   4) Changes Cycle_Manager to call the unique function.
%   5) Adds the model folder to the beginning of the MATLAB path at InitFcn.
%
% It DOES NOT delete old TCN files or archives.
% ================================================================

clc

%% 1. Get current model
mdl = bdroot;

if isempty(mdl)
    mdl = 'banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE';
    if ~bdIsLoaded(mdl)
        load_system(mdl);
    end
end

modelFile = get_param(mdl,'FileName');

if isempty(modelFile)
    error('Cannot determine the current Simulink model file.');
end

modelFolder = fileparts(modelFile);

fprintf('\n============================================================\n');
fprintf(' DELTA ROBOT - AI COMMIT PATH PATCH\n');
fprintf('============================================================\n');
fprintf('Model       : %s\n',mdl);
fprintf('Model file  : %s\n',modelFile);
fprintf('Model folder: %s\n',modelFolder);

%% 2. Show every old AI_CYCLE_COMMIT found by MATLAB
fprintf('\n--- AI_CYCLE_COMMIT currently visible on MATLAB path ---\n');

oldWhich = which('AI_CYCLE_COMMIT','-all');

if isempty(oldWhich)
    fprintf('No AI_CYCLE_COMMIT is currently visible on the MATLAB path.\n');
elseif ischar(oldWhich)
    fprintf('%s\n',oldWhich);
else
    for k = 1:numel(oldWhich)
        fprintf('%s\n',oldWhich{k});
    end
end

%% 3. Verify the intended NEW exporter in the model folder
sourceFile = fullfile(modelFolder,'AI_CYCLE_COMMIT.m');

if ~isfile(sourceFile)
    error(['The intended exporter was not found here:\n%s\n' ...
           'Put the NEW 20-column AI_CYCLE_COMMIT.m next to the SLX model.'], ...
           sourceFile);
end

src = fileread(sourceFile);

isNew20 = contains(src,'cycle_time_s') && ...
          contains(src,'move_time_s') && ...
          contains(src,'AI DATASET EXPORT');

looksLegacy = contains(lower(src),'background tcn') || ...
              contains(src,'AI_CYCLE_ARCHIVE') || ...
              contains(lower(src),'tcn training');

if ~isNew20
    error(['The AI_CYCLE_COMMIT.m beside the model does not look like the ' ...
           'new 20-column exporter. Do not patch the model yet.']);
end

if looksLegacy
    error(['The AI_CYCLE_COMMIT.m beside the model still contains legacy ' ...
           'TCN/archive code. Replace it with the new 20-column exporter first.']);
end

fprintf('\nVerified NEW 20-column exporter:\n%s\n',sourceFile);

%% 4. Create a uniquely named exporter to eliminate path collisions
targetName = 'AI_CYCLE_COMMIT_CSV20';
targetFile = fullfile(modelFolder,[targetName '.m']);

% Replace only the function declaration/name references in the file.
newSrc = regexprep(src, ...
    'function\s+AI_CYCLE_COMMIT\s*\(', ...
    ['function ' targetName '('], ...
    'once');

if strcmp(newSrc,src)
    error('Could not rename the function declaration in AI_CYCLE_COMMIT.m.');
end

fid = fopen(targetFile,'w');

if fid < 0
    error('Cannot create: %s',targetFile);
end

cleanupFile = onCleanup(@() fclose(fid));
fwrite(fid,newSrc,'char');
clear cleanupFile

fprintf('Created unique exporter:\n%s\n',targetFile);

%% 5. Put model folder first on MATLAB path now
addpath(modelFolder,'-begin');
rehash;

%% 6. Patch the MATLAB Function block Cycle_Manager
blockPath = [mdl '/AI_Continuous_Cycle_Manager/Cycle_Manager'];

rt = sfroot;
charts = rt.find('-isa','Stateflow.EMChart');

chart = [];

for k = 1:numel(charts)
    try
        if strcmp(charts(k).Path,blockPath)
            chart = charts(k);
            break;
        end
    catch
    end
end

if isempty(chart)
    error('Could not find MATLAB Function block: %s',blockPath);
end

oldScript = chart.Script;

if ~contains(oldScript,'AI_CYCLE_COMMIT')
    error('Cycle_Manager does not contain an AI_CYCLE_COMMIT call.');
end

newScript = strrep(oldScript,'AI_CYCLE_COMMIT',targetName);

chart.Script = newScript;

fprintf('\nCycle_Manager patched:\n');
fprintf('  AI_CYCLE_COMMIT  -->  %s\n',targetName);

%% 7. Make model folder authoritative every time this model initializes
oldInit = get_param(mdl,'InitFcn');

pathLine = ...
    'modelFolder = fileparts(get_param(bdroot,''FileName'')); addpath(modelFolder,''-begin'');';

if ~contains(oldInit,'addpath(modelFolder')
    newInit = [pathLine newline oldInit];
    set_param(mdl,'InitFcn',newInit);
    fprintf('InitFcn updated to prioritize model folder.\n');
else
    fprintf('InitFcn already prioritizes the model folder.\n');
end

%% 8. Save model
save_system(mdl);

%% 9. Clear cached function resolution and verify
clear AI_CYCLE_COMMIT
clear AI_CYCLE_COMMIT_CSV20
rehash

resolved = which(targetName,'-all');

fprintf('\n--- Unique exporter resolution ---\n');

if isempty(resolved)
    error('%s is not visible after patch.',targetName);
elseif ischar(resolved)
    fprintf('%s\n',resolved);
else
    for k = 1:numel(resolved)
        fprintf('%s\n',resolved{k});
    end
end

fprintf('\n============================================================\n');
fprintf(' PATCH COMPLETE\n');
fprintf('============================================================\n');
fprintf('Old background TCN/archive code is no longer called by Cycle_Manager.\n');
fprintf('No old archive or TCN files were deleted.\n');
fprintf('\nNext:\n');
fprintf('  1) Ctrl+D in Simulink.\n');
fprintf('  2) Run one production Cycle.\n');
fprintf('  3) Expected output must say: DELTA ROBOT - AI DATASET EXPORT.\n');
fprintf('  4) Expected CSV: AI_CSV_Data\\Valid\\Cycle_....csv\n');
fprintf('  5) You should NOT see: BACKGROUND TCN TRAINING or AI CYCLE ARCHIVE.\n');
fprintf('============================================================\n');
