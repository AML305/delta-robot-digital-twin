%% CONSTANT-Z CIRCLE SIMULATION
% Run main_circle in the folder containing the project. Radius 25 mm, Z = -300 mm.
% Circle phase: 2-14 s; approach phase 0-2 s moves Z from home; final hold 14-15 s.
% Keep main next to the project and run_results folders when moving to another machine.
% The program locates files in the folder tree itself; no drive paths need editing.
% Requirements: licensed MATLAB, Simulink, Simscape and Simscape Multibody.
%
% Flow: find project -> check FK/IK/Jacobian -> build helix model
% -> simulate -> check tracking -> export MAT, CSV, PNG and log.
% Results are saved in output/circle_runs/<run timestamp>; earlier results are kept.
% mainResult is a summary struct with status, folders and error metrics.
%
% Scope: offline simulation; no ROS2 connection, STM32 flashing or real-robot run.
% Transform Sensor is a sensor inside Simscape; this deviation is not a measurement
% error on the real robot. Helix geometry is configured in HELIX_CONFIG.m.
mainResult = delta_main_entry(fileparts(mfilename('fullpath')));

function summary = delta_main_entry(anchor)
% DELTA_MAIN_ENTRY Orchestrate the whole offline simulation flow.
% Input anchor: folder containing main, used as search root and output location.
% Output summary: status, MATLAB version, paths and tracking metrics.
% On an ordinary error: write errorReport to main_status, then rethrow.
% onCleanup restores Current Folder and the MATLAB path when the function exits.
if isempty(anchor), anchor = pwd; end
originalPath = path; originalFolder = pwd;
restore = onCleanup(@() restore_environment(originalFolder,originalPath)); %#ok<NASGU>
fprintf('\nDELTA MAIN | %s\n',char(datetime('now')));
assert(~isempty(ver('simulink')),'DeltaMain:Dependency','Simulink is required.');
assert(~isempty(ver('simscape')),'DeltaMain:Dependency','Simscape is required.');
assert(license('test','SimMechanics') && ~isempty(which('sm_lib')),...
    'DeltaMain:Dependency','Simscape Multibody installation and license are required.');
[project,helpers,anchor] = resolve_runtime_location(anchor);
fprintf('Project: %s\nHelpers: %s\n',project,helpers);
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
% Each run has its own folder; cache and generated code are not written into the sources.
out = fullfile(anchor,'output','circle_runs',stamp);
mkdir(out); mkdir(fullfile(out,'cache')); mkdir(fullfile(out,'codegen'));
summary = struct('status','started','project',project,'helpers',helpers,...
    'output',out,'matlabVersion',version,'started',char(datetime('now')),...
    'scope','Offline prescribed-motion Simscape; not experimental robot validation');
save_status(out,summary);
diary(fullfile(out,'main.log'));
try
    addpath(fullfile(project,'MATLAB'),'-begin');
    addpath(fullfile(project,'SIMULINK'),'-begin');
% Copy the model and helper functions to the run folder to keep the originals intact.
    names = {'BUILD_SIMSCAPE_HELIX.m','HELIX_CONFIG.m','helix_prepare.m',...
        'helix_initialize.m','PLOT_HELIX_TRACKING.m','DeltaRobot_Simscape_Helix.slx'};
    for k=1:numel(names)
        copyfile(fullfile(helpers,names{k}),fullfile(out,names{k}));
    end
% The circle is the pitch = 0 case of the verified helix generator.
% Only edit the configuration in the copy; do not change the original helix profile.
    cfgText = sprintf(['function cfg=HELIX_CONFIG()\n' ...
        'cfg.radius_mm=25; cfg.turns=1; cfg.pitch_mm=0;\n' ...
        'cfg.start_z_mm=-300; cfg.approach_s=2; cfg.helix_s=12;\n' ...
        'cfg.settle_s=1; cfg.dt_s=0.005;\nend\n']);
    write_text(fullfile(out,'HELIX_CONFIG.m'),cfgText);
% The old helper finds the project by a fixed folder name.
% Only patch the project assignment line in the copy with the result just found.
    f=fullfile(out,'helix_prepare.m'); content=fileread(f);
    replacement=['project=''' strrep(project,'''','''''') ''';'];
    lines=regexp(content,'\r\n|\n|\r','split'); count=0;
    for k=1:numel(lines)
        if startsWith(strtrim(lines{k}),'project=')
            lines{k}=replacement; count=count+1;
        end
    end
    assert(count==1,'DeltaMain:Helper','Expected one project assignment in helix_prepare.m.');
    write_text(f,strjoin(lines,newline));
    addpath(out,'-begin'); cd(out); rehash;
    Simulink.fileGenControl('set','CacheFolder',fullfile(out,'cache'),...
        'CodeGenFolder',fullfile(out,'codegen'),'createDir',true);
    summary.status='kinematic_verification'; save_status(out,summary);
% Step 1: cross-check FK/IK and the Jacobian before running the multibody mechanism.
    fprintf('[1/4] Kinematic and Jacobian verification\n');
    verification = verify_kinematics();
    save(fullfile(out,'kinematic_verification.mat'),'verification');
    writetable(struct2table(verification),fullfile(out,'kinematic_verification.csv'));
    summary.status='building_model'; save_status(out,summary);
% Step 2: fix CAD references in the copy and create the helix trajectory input.
    fprintf('[2/4] Resolving CAD references and building helix\n');
    mdl='DeltaRobot_Simscape_Helix';
    assert(~bdIsLoaded(mdl),'DeltaMain:ModelOpen',...
        'Close the existing DeltaRobot_Simscape_Helix model, then rerun main.');
    load_system(fullfile(out,[mdl '.slx']));
    modelCleanup=onCleanup(@() close_model(mdl)); %#ok<NASGU>
    resolve_geometry(mdl,project);
% Disable auto-open of Mechanics Explorer so the batch flow does not depend on a 3D window.
    params=get_param(mdl,'ObjectParameters');
    if isfield(params,'SimMechanicsOpenEditorOnUpdate')
        set_param(mdl,'SimMechanicsOpenEditorOnUpdate','off');
    end
    save_system(mdl);
    BUILD_SIMSCAPE_HELIX();
    summary.status='simulating'; save_status(out,summary);
% Step 3: sim returns simulation output; elapsed is wall-clock run time on the machine,
% unlike simulatedSeconds, which is the motion time inside the model.
    fprintf('[3/4] Simulating 15 seconds; please wait\n');
    timer=tic; result=sim(mdl); elapsed=toc(timer);
    save(fullfile(out,'helix_result.mat'),'result','elapsed','-v7.3');
    summary.status='plotting_and_verifying'; save_status(out,summary);
% Step 4: measure the end-effector centre with Transform Sensor, convert to the robot frame,
% compare with the reference trajectory and export 3D and XYZ-vs-time plots.
    fprintf('[4/4] Checking sensor trajectory and exporting plots\n');
    tracking=PLOT_HELIX_TRACKING(false);
% Check Z only during the circle phase, excluding the move from home to the start point.
    mask=tracking.helixMask;
    refZ=tracking.reference_mm(mask,3); actualZ=tracking.measured_mm(mask,3);
    assert(max(abs(refZ+300))<1e-9,'Circle reference Z is not constant.');
    summary.profile='circle'; summary.radius_mm=25; summary.z_plane_mm=-300;
    summary.circleInterval_s=[2 14];
    summary.maxZDeviation_mm=max(abs(actualZ+300));
    summary.peakToPeakZ_mm=max(actualZ)-min(actualZ);
    summary.rmsePosition_mm=sqrt(mean(sum(tracking.error_mm(mask,:).^2,2)));
    radial=sqrt(sum(tracking.measured_mm(mask,1:2).^2,2));
    summary.maxRadialError_mm=max(abs(radial-25));
    summary.referenceClosure_mm=norm(tracking.reference_mm(find(mask,1),:)-tracking.reference_mm(find(mask,1,'last'),:));
    copyfile(fullfile(out,'helix_center_tracking.csv'),fullfile(out,'circle_center_tracking.csv'));
    copyfile(fullfile(out,'helix_tracking.mat'),fullfile(out,'circle_tracking.mat'));
    f=figure('Visible','off','Color','w','Position',[100 100 1100 460]);
    tiledlayout(1,2);
    nexttile; plot(tracking.reference_mm(mask,1),tracking.reference_mm(mask,2),'k--'); hold on;
    plot(tracking.measured_mm(mask,1),tracking.measured_mm(mask,2),'b-');
    axis equal; grid on; xlabel('X (mm)');ylabel('Y (mm)');
    title('Circle in robot XY plane, Z = -300 mm');legend('Reference','Simscape center');
    nexttile;plot(tracking.time_s(mask),actualZ+300);grid on;
    xlabel('Time (s)');ylabel('Z minus reference (mm)');title('Out-of-plane deviation');
    exportgraphics(f,fullfile(out,'circle_xy_and_z_error.png'),'Resolution',160);close(f);
    copyfile(fullfile(out,'helix_xyz_vs_time.png'),fullfile(out,'circle_xyz_vs_time.png'));
    fprintf('CIRCLE: maximum Z deviation %.6f mm; reference closure %.9g mm\n',summary.maxZDeviation_mm,summary.referenceClosure_mm);
    summary.status='complete'; summary.elapsedSimulationSeconds=elapsed;
    summary.simulatedSeconds=result.tout(end);
    summary.rmseXYZ_mm=tracking.rmseXYZ_mm;
% RMSE XYZ is in mm; maxErrorNorm_mm is the maximum norm of the error vector.
% The helix phase mask and check thresholds are in PLOT_HELIX_TRACKING.m.
    summary.maxErrorNorm_mm=tracking.maxErrorNorm_mm;
    summary.homeError_mm=tracking.homeError_mm;
    summary.finished=char(datetime('now')); save_status(out,summary);
    fprintf('\nDELTA MAIN COMPLETE\nOutput: %s\n',out);
    disp(summary);
    if usejava('desktop')
        figure('Name','Delta helix 3D'); image(imread(fullfile(out,'helix_3d_tracking.png')));axis image off;
        figure('Name','Delta XYZ tracking'); image(imread(fullfile(out,'helix_xyz_vs_time.png')));axis image off;
    end
catch ME
% Keep the error report to know where it stopped; an error is not treated as success.
    summary.status='failed'; summary.errorIdentifier=ME.identifier;
    summary.errorReport=getReport(ME,'extended','hyperlinks','off');
    summary.finished=char(datetime('now')); save_status(out,summary);
    fprintf(2,'%s\n',summary.errorReport); diary off; rethrow(ME);
end
diary off;
end

function [project,helpers,anchor]=resolve_runtime_location(runtimeFolder)
% RESOLVE_RUNTIME_LOCATION Find the real location when Live Editor runs a temp copy.
% mfilename in a Live Script may point to Temp/Editor_... instead of the original file.
% Prefer the open main document, then Current Folder and its parent folders.
% Does not store fixed machine paths and does not scan whole drives.
candidates={};
try
    active=matlab.desktop.editor.getActive;
    if ~isempty(active)
        [f,n]=fileparts(active.Filename);
        if strcmpi(n,'main'),candidates{end+1}=f;end
    end
    docs=matlab.desktop.editor.getAll;
    for k=1:numel(docs)
        [f,n]=fileparts(docs(k).Filename);
        if strcmpi(n,'main'),candidates{end+1}=f;end %#ok<AGROW>
    end
catch
% Batch mode has no Editor: keep using the file location and pwd.
end
candidates=[candidates,{runtimeFolder,pwd}];
base=candidates;
for k=1:numel(base)
    f=base{k};
    for level=1:3
        parent=fileparts(f);
        if isempty(parent)||strcmp(parent,f),break;end
% Do not scan drive roots, the user folder or the temp tree.
        if isempty(fileparts(parent))||strcmpi(parent,tempdir)||...
                strcmpi(parent,getenv('USERPROFILE')),break;end
        candidates{end+1}=parent;f=parent; %#ok<AGROW>
    end
end
candidates=unique(candidates,'stable');
for k=1:numel(candidates)
    f=candidates{k};
% Editor folders are temp copies; they cannot hold the original project.
    if isempty(f)||~isfolder(f)||contains(f,[filesep 'Editor_']),continue;end
% Only scan candidates that look like the project, to avoid scanning Dropbox too widely.
    if ~isfile(fullfile(f,'main.mlx')) && ~isfolder(fullfile(f,'run_results'))
        continue;
    end
    try
        [project,helpers]=discover_project(f);anchor=f;return;
    catch ME
        if ~ismember(ME.identifier,{'DeltaMain:NotFound','DeltaMain:Helpers'}),rethrow(ME);end
    end
end
error('DeltaMain:Location', ['Cannot find the project folder from the Live Editor location. ' ...
    'Save main.mlx next to run_results and the source folders; set Current Folder ' ...
    'to that folder and then Run All. Do not run the temporary copy in Temp/Editor.']);
end

function [project,helpers]=discover_project(anchor)
% DISCOVER_PROJECT Locate the complete project and helper folder beneath anchor.
% Output project: root holding MATLAB and SIMULINK; helpers: folder with the helix runner.
% Identified by FK, IK, Jacobian and CAD data, not by drive G or machine name.
% With several copies: prefer APP_TEACH_RECIPE and deprioritise REFERENCE_HISTORY.
% Prefer helpers in run_results; avoid copies generated in output/main_runs.
% Only scan the tree containing main, never the whole drive.
files=dir(fullfile(anchor,'**','Delta_Forward_Kinematics.m'));
candidates={}; scores=[];
for k=1:numel(files)
    folder=files(k).folder;
    [candidate,last]=fileparts(folder);
    if ~strcmpi(last,'MATLAB'), continue; end
    required={fullfile(folder,'Delta_Inverse_Kinematics.m'),...
        fullfile(folder,'Delta_Analytical_Jacobian.m'),...
        fullfile(candidate,'SIMULINK','banDiChuyen_tichhop1_smiData.mat')};
    if ~all(cellfun(@isfile,required)), continue; end
    score=100*contains(candidate,'APP_TEACH_RECIPE','IgnoreCase',true)...
        -1000*contains(candidate,'REFERENCE_HISTORY','IgnoreCase',true);
    candidates{end+1}=candidate; scores(end+1)=score; %#ok<AGROW>
end
assert(~isempty(candidates),'DeltaMain:NotFound',...
    'No complete project found beneath %s. Keep main beside the project folders.',anchor);
[~,i]=max(scores); project=candidates{i};
preferred=fullfile(anchor,'run_results');
if valid_helpers(preferred), helpers=preferred; return; end
files=dir(fullfile(anchor,'**','BUILD_SIMSCAPE_HELIX.m'));
for k=1:numel(files)
    f=files(k).folder;
    if contains(f,[filesep 'main_runs' filesep]),continue;end
    if valid_helpers(f),helpers=f;return;end
end
error('DeltaMain:Helpers','No complete helix helper folder found beneath %s.',anchor);
end

function ok=valid_helpers(f)
% VALID_HELPERS Return true if folder f has all models and functions to run the helix.
% Only checks existence; content or dependency errors are reported at run time.
names={'BUILD_SIMSCAPE_HELIX.m','HELIX_CONFIG.m','helix_prepare.m',...
    'helix_initialize.m','PLOT_HELIX_TRACKING.m','DeltaRobot_Simscape_Helix.slx'};
ok=all(cellfun(@(n)isfile(fullfile(f,n)),names));
end

function resolve_geometry(mdl,project)
% RESOLVE_GEOMETRY Restore CAD paths when the project is moved to a new location.
% Walk blocks with ExtGeomFileName and find each file again by name and extension.
% Only edits the open model copy; if a CAD file is missing, stop and report its name.
blocks=find_system(mdl,'LookUnderMasks','all','FollowLinks','on','Type','Block');
for k=1:numel(blocks)
    p=get_param(blocks{k},'DialogParameters');
    if ~isfield(p,'ExtGeomFileName'),continue;end
    old=get_param(blocks{k},'ExtGeomFileName');
    [~,n,e]=fileparts(strrep(old,'\',filesep));
    found=dir(fullfile(project,'**',[n e]));
    found=found(~[found.isdir]);
    assert(~isempty(found),'DeltaMain:CADMissing','Missing CAD geometry: %s',old);
% Prefer CAD directly in the project's SIMULINK folder over archived copies.
    direct=fullfile(project,'SIMULINK',[n e]);
    if isfile(direct), target=direct; else,target=fullfile(found(1).folder,found(1).name);end
    set_param(blocks{k},'ExtGeomFileName',target);
end
end

function rows=verify_kinematics()
% VERIFY_KINEMATICS Check numerical consistency at 5 predefined angle configurations.
% Output rows: case id, FK->IK error (deg), Jacobian deviation and pass status.
% Project FK/IK take degrees; the Jacobian takes rad and returns mm/rad.
% The numerical Jacobian uses central differences with step h = 1e-6 rad.
% Thresholds of 1e-6 deg and 1e-5 relative are implementation-check thresholds,
% not robot accuracy tolerances or a full-workspace verification.
angles=[0 0 0;10 10 10;-20 -10 5;20 25 18;-40 -40 -40];
rows=repmat(struct('caseId',0,'ikErrorDeg',0,'jacobianRelativeError',0,'passed',false),size(angles,1),1);
for k=1:size(angles,1)
    a=angles(k,:); [x,y,z]=Delta_Forward_Kinematics(a(1),a(2),a(3));
    [b,c,d]=Delta_Inverse_Kinematics(x,y,z); err=max(abs([b c d]-a));
    q=deg2rad(a);[J,~,~,~,valid,singular]=Delta_Analytical_Jacobian(q(1),q(2),q(3));
    assert(valid && ~singular && all(isfinite(J(:))),'DeltaMain:Jacobian','Invalid Jacobian.');
    h=1e-6; numeric=zeros(3);
    for j=1:3
        qp=q;qm=q;qp(j)=qp(j)+h;qm(j)=qm(j)-h;
        ap=rad2deg(qp);am=rad2deg(qm);
        [xp,yp,zp]=Delta_Forward_Kinematics(ap(1),ap(2),ap(3));
        [xm,ym,zm]=Delta_Forward_Kinematics(am(1),am(2),am(3));
        numeric(:,j)=([xp;yp;zp]-[xm;ym;zm])/(2*h);
    end
    je=norm(J-numeric,'fro')/max(1,norm(numeric,'fro'));
    assert(err<1e-6 && je<1e-5,'DeltaMain:Verification','FK/IK or Jacobian check failed.');
    rows(k)=struct('caseId',k,'ikErrorDeg',err,'jacobianRelativeError',je,'passed',true); %#ok<AGROW>
end
end

function save_status(out,summary)
% SAVE_STATUS Save the latest status as MAT and human-readable JSON.
% If MATLAB is interrupted abruptly, the JSON shows the last step written; errorReport
% may be missing because the process did not reach the catch branch.
save(fullfile(out,'main_status.mat'),'summary');
write_text(fullfile(out,'main_status.json'),jsonencode(summary,PrettyPrint=true));
end
function write_text(file,content)
% WRITE_TEXT Write UTF-8 text so non-ASCII (e.g. Vietnamese) characters are preserved.
% onCleanup closes the file even if the write fails.
fid=fopen(file,'w','n','UTF-8');assert(fid~=-1,'Cannot write %s',file);
c=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s',content);
end
function close_model(mdl)
% CLOSE_MODEL Close the model opened by main, discarding unsaved changes to the copy.
% The source model was copied before this function is called.
if bdIsLoaded(mdl),close_system(mdl,0);end
end
function restore_environment(folder,oldPath)
% RESTORE_ENVIRONMENT Restore Current Folder and the MATLAB path to their initial state.
% Does not delete the output folder and does not close the user's other models.
cd(folder);path(oldPath);
end
