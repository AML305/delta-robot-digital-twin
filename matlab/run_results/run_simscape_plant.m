root=fileparts(fileparts(mfilename('fullpath')));
project=fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1','RobotDelta_FINAL_20261003');
out=fullfile(root,'run_results');
diary(fullfile(out,'simscape_plant.log'));
try
    addpath(fullfile(project,'MATLAB'));
    cad=fullfile(project,'SIMULINK');
    addpath(cad);
    cd(cad);
    S=load(fullfile(cad,'banDiChuyen_tichhop1_smiData.mat'),'smiData');
    smiData=S.smiData;
    assignin('base','smiData',smiData);
    Simulink.fileGenControl('set','CacheFolder',fullfile(out,'plant_cache'),'CodeGenFolder',fullfile(out,'plant_codegen'),'createDir',true);
    source='banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE';
    load_system(fullfile(cad,[source '.slx']));
    fprintf('Source model loaded\n');
    plant='DeltaRobot_Simscape_Offline';
    new_system(plant);
    add_block([source '/DeltaRobot_ROS_ZERO'],[plant '/DeltaRobot_ROS_ZERO'],'Position',[300 80 500 260]);
    fprintf('Mechanical plant copied\n');
    set_param(plant,'Solver','ode15s','StopTime','2','MaxStep','0.01','ReturnWorkspaceOutputs','on');
    for k=1:3
        name=sprintf('Joint%d',k);
        add_block('simulink/Sources/Sine Wave',[plant '/' name],'Amplitude','deg2rad(2)','Frequency','pi','Phase','-pi/2','Bias','deg2rad(2)','Position',[50 40+70*k 150 70+70*k]);
        add_line(plant,[name '/1'],sprintf('DeltaRobot_ROS_ZERO/%d',k));
        sink=sprintf('MeasuredJoint%d',k);
        add_block('simulink/Sinks/To Workspace',[plant '/' sink],'VariableName',sprintf('q%d_sim',k),'SaveFormat','Timeseries','Position',[580 40+70*k 700 70+70*k]);
        add_line(plant,sprintf('DeltaRobot_ROS_ZERO/%d',k),[sink '/1']);
    end
    % Make geometry references portable for the standalone saved model.
    solids=find_system(plant,'LookUnderMasks','all','FollowLinks','on','Type','Block');
    for k=1:numel(solids)
        params=get_param(solids{k},'DialogParameters');
        if isfield(params,'ExtGeomFileName')
            f=get_param(solids{k},'ExtGeomFileName');
            [~,n,e]=fileparts(f);
            candidate=fullfile(cad,[n e]);
            if isfile(candidate), set_param(solids{k},'ExtGeomFileName',candidate); end
        end
    end
    set_param(plant,'InitFcn',sprintf('S=load(''%s'',''smiData''); smiData=S.smiData;',strrep(fullfile(cad,'banDiChuyen_tichhop1_smiData.mat'),'''','''''')));
    save_system(plant,fullfile(out,[plant '.slx']));
    fprintf('Starting offline Simscape simulation\n');
    t0=tic;
    result=sim(plant);
    elapsed=toc(t0);
    save(fullfile(out,'simscape_plant_result.mat'),'result','elapsed','-v7.3');
    fprintf('SIMSCAPE PLANT SUCCESS: %.6f s simulated; %.3f s wall time\n',result.tout(end),elapsed);
    for k=1:3
        q=result.get(sprintf('q%d_sim',k));
        fprintf('Joint %d: %d samples; measured range %.6f to %.6f rad\n',k,numel(q.Time),min(q.Data(:)),max(q.Data(:)));
    end
catch ME
    fprintf('SIMSCAPE PLANT FAILED:\n%s\n',getReport(ME,'extended','hyperlinks','off'));
end
diary off;
