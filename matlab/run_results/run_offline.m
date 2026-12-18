root = fileparts(fileparts(mfilename('fullpath')));
project = fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261003','RobotDelta_FINAL_20261003');
addpath(fullfile(project,'MATLAB'));
out = fullfile(root,'run_results');
diary(fullfile(out,'matlab_run.log'));
fprintf('OFFLINE RUN: %s\n',datestr(now,31));
angles = [0 0 0;10 10 10;-20 -10 5;20 25 18;-40 -40 -40];
for k=1:size(angles,1)
    a=angles(k,:);
    [x,y,z]=Delta_Forward_Kinematics(a(1),a(2),a(3));
    [b,c,d]=Delta_Inverse_Kinematics(x,y,z);
    err=max(abs([b c d]-a));
    fprintf('MATLAB FK/IK case %d: error %.12g deg\n',k,err);
    assert(err<1e-6);
    [J,~,~,~,valid,singular]=Delta_Analytical_Jacobian(deg2rad(a(1)),deg2rad(a(2)),deg2rad(a(3)));
    assert(all(isfinite(J(:))) && valid && ~singular);
end
traj=Delta_Reference_Trajectory([0 0 -300],[20 20 -300],2,0.01);
maxError=max(sqrt(traj.error_X.^2+traj.error_Y.^2+traj.error_Z.^2));
fprintf('MATLAB trajectory: %d samples, max FK error %.12g mm\n',numel(traj.t),maxError);
assert(maxError<1e-6);
save(fullfile(out,'matlab_trajectory.mat'),'traj');
try
    Dataset=AI_BUILD_CYCLE_DATASET();
    save(fullfile(out,'dataset_summary.mat'),'Dataset');
    M=AI_EVALUATE_ACTIVE_MODEL(fullfile(project,'AI_Error_Model.mat'),Dataset,'test');
    disp(M);
    save(fullfile(out,'active_model_test.mat'),'M');
catch ME
    fprintf('AI PIPELINE FAILED: %s\n',getReport(ME,'extended','hyperlinks','off'));
end
fprintf('OFFLINE RUN FINISHED\n');
diary off;
