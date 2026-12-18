root=fileparts(fileparts(mfilename('fullpath')));
project=fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1','RobotDelta_FINAL_20261003');
G=load(fullfile(project,'SIMULINK','banDiChuyen_tichhop1_smiData.mat'));
S=load(fullfile(root,'run_results','simscape_plant_result.mat'));
R=S.result;
info.smiData=G.smiData;
for name={'X_sim_sensor','Y_sim_sensor','Z_sim_sensor'}
    q=R.get(name{1});
    info.(name{1})=[q.Time(:) double(q.Data(:))];
end
f=fopen(fullfile(root,'run_results','helix_geometry.json'),'w');
fwrite(f,jsonencode(info)); fclose(f);
disp('GEOMETRY EXPORTED');
