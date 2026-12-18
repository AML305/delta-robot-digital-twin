function RUN_SIMSCAPE_HELIX()
folder=fileparts(mfilename('fullpath')); addpath(folder);
diary(fullfile(folder,'helix_run.log'));
try
    Simulink.fileGenControl('set','CacheFolder',fullfile(folder,'helix_cache'),'CodeGenFolder',fullfile(folder,'helix_codegen'),'createDir',true);
    BUILD_SIMSCAPE_HELIX();
    fprintf('Starting 15-second helical center trajectory simulation\n');
    tic;
    result=sim('DeltaRobot_Simscape_Helix');
    elapsed=toc;
    save(fullfile(folder,'helix_result.mat'),'result','elapsed','-v7.3');
    PLOT_HELIX_TRACKING(false);
    fprintf('HELIX SIMULATION COMPLETE: %.3f s wall time\n',elapsed);
    % InitFcn refreshes the model workspace and marks it dirty. Inputs are
    % retained in helix_inputs.mat and reloaded at the next Run.
    close_system('DeltaRobot_Simscape_Helix',0);
catch ME
    fprintf('%s\n',getReport(ME,'extended','hyperlinks','off'));
    if bdIsLoaded('DeltaRobot_Simscape_Helix'), close_system('DeltaRobot_Simscape_Helix',0); end
    diary off; rethrow(ME);
end
diary off;
end
