%% install_cartesian_compensation_shadow.m
% Robot Delta - Install Cartesian_Compensation_Shadow into Simulink
%
% This script performs the complete SHADOW-MODE integration in one run:
%   1) Loads Cartesian_Compensation_Shadow.mat
%   2) Stores LUT/config inside the model workspace
%   3) Creates Cartesian_Compensation_Shadow subsystem
%   4) Branches existing xyz_Cmd, e_xyz, move_step_id, error_Valid signals
%   5) Adds shadow logging blocks
%   6) Updates the diagram ONCE
%   7) Saves a new *_SHADOW.slx copy
%
% SAFETY:
%   - No shadow output is connected to STM32/ROS command blocks.
%   - XYZ_COMP_ENABLE is forced false.
%   - The physical robot command path is not changed.

%% ------------------------------------------------------------------------
% 0. Locate model
% -------------------------------------------------------------------------

preferredModel = "banDiChuyen_ROS_FIXSUBCRIBER";

openModels = string(find_system( ...
    'SearchDepth', 0, ...
    'Type', 'block_diagram'));

openModels(openModels == "simulink") = [];

if any(openModels == preferredModel)
    model = preferredModel;
elseif ~isempty(openModels)
    model = openModels(1);
elseif bdIsLoaded(preferredModel)
    model = preferredModel;
else
    load_system(preferredModel);
    model = preferredModel;
end

fprintf('\nModel selected: %s\n', model);

%% ------------------------------------------------------------------------
% 1. Load validated shadow LUT
% -------------------------------------------------------------------------

shadowFile = "Cartesian_Compensation_Shadow.mat";

assert(isfile(shadowFile), ...
    ['Cartesian_Compensation_Shadow.mat not found in Current Folder. ' ...
     'Run prepare_cartesian_compensation_shadow first.']);

S = load(shadowFile);

requiredVars = { ...
    'XYZ_COMP_LUT_SHADOW', ...
    'XYZ_COMP_VALID_SHADOW', ...
    'XYZ_COMP_ENABLE', ...
    'XYZ_COMP_GAIN'};

for k = 1:numel(requiredVars)
    assert(isfield(S, requiredVars{k}), ...
        'Missing variable in shadow MAT file: %s', requiredVars{k});
end

assert(isequal(size(S.XYZ_COMP_LUT_SHADOW), [26 3]), ...
    'XYZ_COMP_LUT_SHADOW must be 26x3.');

assert(numel(S.XYZ_COMP_VALID_SHADOW) == 26, ...
    'XYZ_COMP_VALID_SHADOW must contain 26 entries.');

% Physical compensation MUST remain disabled.
S.XYZ_COMP_ENABLE = false;

%% ------------------------------------------------------------------------
% 2. Store configuration inside model workspace
% -------------------------------------------------------------------------

mws = get_param(model, 'ModelWorkspace');

assignin(mws, 'XYZ_COMP_LUT_SHADOW', ...
    double(S.XYZ_COMP_LUT_SHADOW));

assignin(mws, 'XYZ_COMP_VALID_SHADOW', ...
    logical(S.XYZ_COMP_VALID_SHADOW(:)));

assignin(mws, 'XYZ_COMP_ENABLE', false);

assignin(mws, 'XYZ_COMP_GAIN', ...
    double(S.XYZ_COMP_GAIN));

fprintf('Shadow LUT copied into model workspace.\n');
fprintf('XYZ_COMP_ENABLE forced to 0.\n');

%% ------------------------------------------------------------------------
% 3. Verify source blocks before changing model
% -------------------------------------------------------------------------

requiredBlocks = { ...
    char(model + "/Trajectory_State_Processing1"), ...
    char(model + "/Tracking_Error_Analysis1"), ...
    char(model + "/DigitalTwinState_BusSelector")};

for k = 1:numel(requiredBlocks)
    assert(getSimulinkBlockHandle(requiredBlocks{k}) ~= -1, ...
        'Required block not found: %s', requiredBlocks{k});
end

%% ------------------------------------------------------------------------
% 4. Remove ONLY a previous shadow installation, if present
% -------------------------------------------------------------------------

shadowName = "Cartesian_Compensation_Shadow";
shadowPath = model + "/" + shadowName;

rootShadowBlocks = [ ...
    shadowPath, ...
    model + "/Shadow_XYZ_Cmd", ...
    model + "/Shadow_Correction", ...
    model + "/Shadow_Predicted_Error", ...
    model + "/Shadow_Predicted_Error_Norm", ...
    model + "/Shadow_Candidate_Selected", ...
    model + "/Shadow_Prediction_Valid", ...
    model + "/Shadow_Physical_Enable"];

for k = 1:numel(rootShadowBlocks)
    p = char(rootShadowBlocks(k));
    if getSimulinkBlockHandle(p) ~= -1
        delete_block(p);
    end
end

%% ------------------------------------------------------------------------
% 5. Choose a clear location to the right of existing root blocks
% -------------------------------------------------------------------------

rootBlocks = find_system( ...
    model, ...
    'SearchDepth', 1, ...
    'Type', 'Block');

maxRight = 1000;

for k = 1:numel(rootBlocks)
    try
        pos = get_param(rootBlocks{k}, 'Position');
        maxRight = max(maxRight, pos(3));
    catch
    end
end

x0 = maxRight + 180;
y0 = 250;

%% ------------------------------------------------------------------------
% 6. Create shadow subsystem
% -------------------------------------------------------------------------

add_block( ...
    'simulink/Ports & Subsystems/Subsystem', ...
    char(shadowPath), ...
    'Position', [x0 y0 x0+260 y0+270]);

Simulink.SubSystem.deleteContents(char(shadowPath));

% -------------------------
% Inports
% -------------------------

inNames = { ...
    'xyz_cmd', ...
    'e_xyz', ...
    'move_step_id', ...
    'error_valid'};

inY = [45 95 145 195];

for k = 1:4
    p = char(shadowPath + "/" + inNames{k});
    add_block( ...
        'simulink/Ports & Subsystems/In1', ...
        p, ...
        'Port', num2str(k), ...
        'Position', [25 inY(k) 55 inY(k)+14]);
end

% -------------------------
% Constants
% -------------------------

add_block( ...
    'simulink/Sources/Constant', ...
    char(shadowPath + "/XYZ_COMP_LUT"), ...
    'Value', 'XYZ_COMP_LUT_SHADOW', ...
    'OutDataTypeStr', 'double', ...
    'Position', [25 255 175 285]);

add_block( ...
    'simulink/Sources/Constant', ...
    char(shadowPath + "/XYZ_COMP_VALID"), ...
    'Value', 'XYZ_COMP_VALID_SHADOW', ...
    'OutDataTypeStr', 'boolean', ...
    'Position', [25 305 175 335]);

add_block( ...
    'simulink/Sources/Constant', ...
    char(shadowPath + "/XYZ_COMP_GAIN"), ...
    'Value', 'XYZ_COMP_GAIN', ...
    'OutDataTypeStr', 'double', ...
    'Position', [25 355 175 385]);

add_block( ...
    'simulink/Sources/Constant', ...
    char(shadowPath + "/XYZ_COMP_ENABLE"), ...
    'Value', 'XYZ_COMP_ENABLE', ...
    'OutDataTypeStr', 'boolean', ...
    'Position', [25 405 175 435]);

% -------------------------
% MATLAB Function
% -------------------------

fnPath = shadowPath + "/Shadow_Processing";

add_block( ...
    'simulink/User-Defined Functions/MATLAB Function', ...
    char(fnPath), ...
    'Position', [255 95 500 340]);

rt = sfroot;

chart = rt.find( ...
    '-isa', 'Stateflow.EMChart', ...
    'Path', char(fnPath));

assert(~isempty(chart), ...
    'Could not access MATLAB Function block: %s', fnPath);

if numel(chart) > 1
    chart = chart(1);
end

codeLines = [ ...
"function [xyz_shadow, correction_xyz, predicted_e_xyz, predicted_error_norm, candidate_selected, prediction_valid, physical_enable] = Shadow_Processing(xyz_cmd,e_xyz,move_step_id,error_valid,lut,valid_lut,gain,physical_enable_in)"
"%#codegen"
""
"% SHADOW MODE ONLY."
"% No output of this function is connected to the physical command path."
""
"xyz = zeros(3,1);"
"err = zeros(3,1);"
"corr = zeros(3,1);"
""
"xyz(1) = double(xyz_cmd(1));"
"xyz(2) = double(xyz_cmd(2));"
"xyz(3) = double(xyz_cmd(3));"
""
"err(1) = double(e_xyz(1));"
"err(2) = double(e_xyz(2));"
"err(3) = double(e_xyz(3));"
""
"candidate_selected = false;"
"prediction_valid = false;"
"physical_enable = logical(physical_enable_in);"
""
"% move_step_id is 0..25; MATLAB LUT row is step_id + 1."
"idx = double(uint8(move_step_id)) + 1.0;"
""
"if idx >= 1.0 && idx <= 26.0"
"    if logical(valid_lut(idx))"
"        corr(1) = double(gain) * double(lut(idx,1));"
"        corr(2) = double(gain) * double(lut(idx,2));"
"        corr(3) = double(gain) * double(lut(idx,3));"
"        candidate_selected = true;"
"    end"
"end"
""
"% Candidate corrected command for shadow simulation only."
"xyz_shadow = xyz + corr;"
"correction_xyz = corr;"
""
"% Static-bias shadow prediction:"
"% measured error = command - actual"
"% predicted residual after correction ~= measured error - correction"
"predicted_e_xyz = err - corr;"
"predicted_error_norm = sqrt(predicted_e_xyz(1)^2 + predicted_e_xyz(2)^2 + predicted_e_xyz(3)^2);"
""
"if logical(error_valid) && candidate_selected"
"    prediction_valid = true;"
"end"
""
"end"];

chart.Script = char(join(codeLines, newline));

% -------------------------
% Outports
% -------------------------

outNames = { ...
    'xyz_cmd_shadow', ...
    'correction_xyz', ...
    'predicted_e_xyz', ...
    'predicted_error_norm', ...
    'candidate_selected', ...
    'prediction_valid', ...
    'physical_enable'};

outY = [45 95 145 195 245 295 345];

for k = 1:7
    p = char(shadowPath + "/" + outNames{k});
    add_block( ...
        'simulink/Ports & Subsystems/Out1', ...
        p, ...
        'Port', num2str(k), ...
        'Position', [585 outY(k) 615 outY(k)+14]);
end

%% ------------------------------------------------------------------------
% 7. Wire subsystem internally
% -------------------------------------------------------------------------

% Existing-signal inputs -> MATLAB Function inputs 1..4
for k = 1:4
    add_line( ...
        char(shadowPath), ...
        sprintf('%s/1', inNames{k}), ...
        sprintf('Shadow_Processing/%d', k), ...
        'autorouting', 'on');
end

% Constants -> MATLAB Function inputs 5..8
constNames = { ...
    'XYZ_COMP_LUT', ...
    'XYZ_COMP_VALID', ...
    'XYZ_COMP_GAIN', ...
    'XYZ_COMP_ENABLE'};

for k = 1:4
    add_line( ...
        char(shadowPath), ...
        sprintf('%s/1', constNames{k}), ...
        sprintf('Shadow_Processing/%d', k+4), ...
        'autorouting', 'on');
end

% MATLAB Function outputs -> Outports
for k = 1:7
    add_line( ...
        char(shadowPath), ...
        sprintf('Shadow_Processing/%d', k), ...
        sprintf('%s/1', outNames{k}), ...
        'autorouting', 'on');
end

%% ------------------------------------------------------------------------
% 8. Branch EXISTING root signals into shadow subsystem
%
% No existing line is removed.
% -------------------------------------------------------------------------

% xyz_Cmd = Trajectory_State_Processing1 output 4
add_line( ...
    char(model), ...
    'Trajectory_State_Processing1/4', ...
    char(shadowName + "/1"), ...
    'autorouting', 'on');

% e_xyz = Tracking_Error_Analysis1 output 2
add_line( ...
    char(model), ...
    'Tracking_Error_Analysis1/2', ...
    char(shadowName + "/2"), ...
    'autorouting', 'on');

% authoritative move_step_id = DigitalTwinState_BusSelector output 20
add_line( ...
    char(model), ...
    'DigitalTwinState_BusSelector/20', ...
    char(shadowName + "/3"), ...
    'autorouting', 'on');

% error_Valid = Tracking_Error_Analysis1 output 14
add_line( ...
    char(model), ...
    'Tracking_Error_Analysis1/14', ...
    char(shadowName + "/4"), ...
    'autorouting', 'on');

%% ------------------------------------------------------------------------
% 9. Add shadow To Workspace loggers
% -------------------------------------------------------------------------

loggerNames = { ...
    'Shadow_XYZ_Cmd', ...
    'Shadow_Correction', ...
    'Shadow_Predicted_Error', ...
    'Shadow_Predicted_Error_Norm', ...
    'Shadow_Candidate_Selected', ...
    'Shadow_Prediction_Valid', ...
    'Shadow_Physical_Enable'};

loggerVars = loggerNames;

for k = 1:7

    bp = char(model + "/" + loggerNames{k});

    add_block( ...
        'simulink/Sinks/To Workspace', ...
        bp, ...
        'VariableName', loggerVars{k}, ...
        'SaveFormat', 'Array', ...
        'MaxDataPoints', 'inf', ...
        'Decimation', '1', ...
        'SampleTime', '-1', ...
        'Position', ...
        [x0+410 y0+(k-1)*55 x0+590 y0+30+(k-1)*55]);

    add_line( ...
        char(model), ...
        sprintf('%s/%d', shadowName, k), ...
        sprintf('%s/1', loggerNames{k}), ...
        'autorouting', 'on');
end

%% ------------------------------------------------------------------------
% 10. One diagram update
% -------------------------------------------------------------------------

fprintf('\nUpdating Simulink diagram once...\n');

set_param(model, 'SimulationCommand', 'update');

fprintf('UPDATE DIAGRAM: PASS\n');

%% ------------------------------------------------------------------------
% 11. Safety verification
% -------------------------------------------------------------------------

mwsEnable = evalin(mws, 'XYZ_COMP_ENABLE');

assert(~logical(mwsEnable), ...
    'Safety check failed: XYZ_COMP_ENABLE must remain false.');

fprintf('SAFETY CHECK: XYZ_COMP_ENABLE = 0\n');
fprintf('Shadow outputs are NOT connected to robot command blocks.\n');

%% ------------------------------------------------------------------------
% 12. Save as a NEW model file
% -------------------------------------------------------------------------

currentFile = get_param(model, 'FileName');

if strlength(string(currentFile)) == 0
    outFile = fullfile(pwd, char(model + "_SHADOW.slx"));
else
    [folder, base, ~] = fileparts(currentFile);

    if endsWith(base, '_SHADOW')
        outBase = base;
    else
        outBase = base + "_SHADOW";
    end

    outFile = fullfile(folder, outBase + ".slx");
end

save_system(model, outFile);

fprintf('\n============================================================\n');
fprintf('CARTESIAN COMPENSATION SHADOW INSTALLATION: PASS\n');
fprintf('Saved model:\n  %s\n', outFile);
fprintf('\nCreated root subsystem:\n');
fprintf('  Cartesian_Compensation_Shadow\n');
fprintf('\nShadow logs:\n');
for k = 1:numel(loggerNames)
    fprintf('  %s\n', loggerNames{k});
end
fprintf('\nPhysical compensation remains OFF.\n');
fprintf('============================================================\n');
