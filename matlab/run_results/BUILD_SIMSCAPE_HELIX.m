function BUILD_SIMSCAPE_HELIX()
folder=fileparts(mfilename('fullpath')); addpath(folder);
H=helix_prepare();
save(fullfile(folder,'helix_inputs.mat'),'H');
source=fullfile(folder,'DeltaRobot_Simscape_Offline.slx');
target=fullfile(folder,'DeltaRobot_Simscape_Helix.slx');
if ~isfile(target), copyfile(source,target); end
mdl='DeltaRobot_Simscape_Helix';
load_system(target);
mw=get_param(mdl,'ModelWorkspace');
mw.DataSource='Model File';
set_param(mdl,'InitFcn','addpath(fileparts(get_param(bdroot,''FileName''))); helix_initialize(bdroot);');
helix_initialize(mdl);
set_param(mdl,'StopTime',num2str(H.time_s(end)),'Solver','ode15s','MaxStep','0.005','RelTol','1e-5','ReturnWorkspaceOutputs','on');
% Keep CAD visible. Changing only the source inputs and the measuring frame.
plant=[mdl '/DeltaRobot_ROS_ZERO'];
for k=1:3
    src=[mdl sprintf('/Joint%d',k)];
    if ~strcmp(get_param(src,'BlockType'),'FromWorkspace')
        plantPorts=get_param(plant,'PortHandles');
        oldInputLine=get_param(plantPorts.Inport(k),'Line');
        if oldInputLine~=-1, delete_line(oldInputLine); end
        pos=get_param(src,'Position'); delete_block(src);
        add_block('simulink/Sources/From Workspace',src,'Position',pos);
        add_line(mdl,sprintf('Joint%d/1',k),sprintf('DeltaRobot_ROS_ZERO/%d',k),'autorouting','on');
    end
    set_param(src,'VariableName',sprintf('q%d_helix',k),'Interpolate','on');
end
% Put a physical frame at the center of the platform's six attachment points.
frame=[plant '/EndEffector_Center'];
sensor=[plant '/Transform' newline 'Sensor'];
if getSimulinkBlockHandle(frame)<0
    sensorPorts=get_param(sensor,'PortHandles');
    oldLine=get_param(sensorPorts.RConn(1),'Line');
    delete_line(oldLine);
    add_block([plant '/Transform'],frame,'Position',[1480 500 1520 540]);
    set_param(frame,'RotationMethod','None','TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(H.centerLocal_mm,16),'TranslationCartesianOffsetUnits','mm');
    platePorts=get_param([plant '/Cum_TayGap_1_RIGID'],'PortHandles');
    centerPorts=get_param(frame,'PortHandles');
    add_line(plant,platePorts.RConn(1),centerPorts.LConn(1),'autorouting','on');
    add_line(plant,centerPorts.RConn(1),sensorPorts.RConn(1),'autorouting','on');
end
set_param(sensor,'MeasurementFrame','World');
% Expose center XYZ at top level for time tracking in Simulink Scope.
converterNames={['PS-Simulink' newline 'Converter2'],['PS-Simulink' newline 'Converter4'],['PS-Simulink' newline 'Converter5']};
for k=1:3
    portName=sprintf('EE_%c_World_mm','X'+k-1);
    portPath=[plant '/' portName];
    if getSimulinkBlockHandle(portPath)<0
        add_block('simulink/Sinks/Out1',portPath,'Port',num2str(k+3),'Position',[1810 590+50*k 1840 610+50*k]);
        add_line(plant,[converterNames{k} '/1'],[portName '/1'],'autorouting','on');
    end
end
if getSimulinkBlockHandle([mdl '/EE_Center_XYZ'])<0
    add_block('simulink/Signal Routing/Mux',[mdl '/EE_Center_XYZ'],'Inputs','3','Position',[560 320 565 400]);
    for k=1:3
        add_line(mdl,sprintf('DeltaRobot_ROS_ZERO/%d',k+3),sprintf('EE_Center_XYZ/%d',k),'autorouting','on');
    end
    add_block('simulink/Sources/From Workspace',[mdl '/EE_Reference_XYZ'],'VariableName','ee_reference','Position',[350 450 510 485]);
    add_block('simulink/Sinks/Scope',[mdl '/EE_Center_Tracking_vs_Time'],'NumInputPorts','2','Position',[700 330 780 400]);
    add_line(mdl,'EE_Center_XYZ/1','EE_Center_Tracking_vs_Time/1');
    add_line(mdl,'EE_Reference_XYZ/1','EE_Center_Tracking_vs_Time/2','autorouting','on');
end
save_system(mdl,target);
fprintf('BUILT: %s\n',target);
end
