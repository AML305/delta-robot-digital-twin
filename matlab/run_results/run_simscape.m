root=fileparts(fileparts(mfilename('fullpath')));
project=fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1','RobotDelta_FINAL_20261003');
out=fullfile(root,'run_results');
diary(fullfile(out,'simscape_run.log'));
try
    run(fullfile(project,'SETUP_PROJECT.m'));
    cd(fullfile(project,'SIMULINK'));
    Simulink.fileGenControl('set','CacheFolder',fullfile(out,'simscape_cache'),'CodeGenFolder',fullfile(out,'simscape_codegen'),'createDir',true);
    mdl='banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE';
    load_system(fullfile(pwd,[mdl '.slx']));
    fprintf('MODEL LOADED: %s\n',get_param(mdl,'FileName'));
    fprintf('Solver: %s; StopTime: %s\n',get_param(mdl,'Solver'),get_param(mdl,'StopTime'));
    blocks=find_system(mdl,'LookUnderMasks','all','FollowLinks','on','Type','Block');
    fprintf('Block count: %d\n',numel(blocks));
    for k=1:numel(blocks)
        ref=get_param(blocks{k},'ReferenceBlock');
        if contains(ref,'ros2')
            fprintf('ROS BLOCK: %s | %s\n',blocks{k},ref);
            disp(get_param(blocks{k},'DialogParameters'));
        end
    end
    input=Simulink.SimulationInput(mdl);
    input=input.setModelParameter('StopTime','2','ReturnWorkspaceOutputs','on');
    start=tic;
    simOut=sim(input);
    elapsed=toc(start);
    save(fullfile(out,'simscape_result.mat'),'simOut','elapsed','-v7.3');
    fprintf('SIMSCAPE SUCCESS: 2 simulated seconds; %.3f wall seconds\n',elapsed);
catch ME
    fprintf('SIMSCAPE FAILED:\n%s\n',getReport(ME,'extended','hyperlinks','off'));
end
diary off;
