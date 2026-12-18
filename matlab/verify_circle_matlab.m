function report = verify_circle_matlab(runFolder)
% Independent verification of the data saved after the Simscape circle run.
% Does not control the real robot. The thresholds below are simulation regression limits.
assert(isfolder(runFolder),'Result folder does not exist.');
S=load(fullfile(runFolder,'helix_inputs.mat'),'H');H=S.H;
S=load(fullfile(runFolder,'helix_result.mat'),'result');R=S.result;
report=struct('status','running','runFolder',runFolder,'matlabVersion',version);
report.tests=struct('name',{},'passed',{},'value',{},'limit',{});
try
    tRef=H.time_s(:); xyz=H.referenceTask_mm;
    circle=tRef>=H.cfg.approach_s & tRef<=H.cfg.approach_s+H.cfg.helix_s;
    addtest('reference_samples',numel(tRef)==3001,numel(tRef),3001);
    addtest('reference_time_monotonic',all(diff(tRef)>0),min(diff(tRef)),0);
    addtest('reference_Z_constant',max(abs(xyz(circle,3)+300))<1e-9,max(abs(xyz(circle,3)+300)),1e-9);
    radius=sqrt(sum(xyz(circle,1:2).^2,2));
    addtest('reference_radius_25mm',max(abs(radius-25))<1e-9,max(abs(radius-25)),1e-9);
    a=find(circle,1);b=find(circle,1,'last');closure=norm(xyz(a,:)-xyz(b,:));
    addtest('reference_closed_circle',closure<1e-9,closure,1e-9);
    phi=unwrap(atan2(xyz(circle,2),xyz(circle,1)));
    addtest('reference_one_turn',abs(phi(end)-phi(1)-2*pi)<1e-9,phi(end)-phi(1),2*pi);
    addtest('simulation_finished_15s',abs(R.tout(end)-15)<1e-9,R.tout(end),15);
    x=R.get('X_sim_sensor');y=R.get('Y_sim_sensor');z=R.get('Z_sim_sensor');
    t=x.Time(:);
    addtest('sensor_time_monotonic',all(diff(t)>0),min(diff(t)),0);
    world=[double(x.Data(:)),interp1(y.Time,double(y.Data(:)),t),interp1(z.Time,double(z.Data(:)),t)];
    measured=(world-H.worldOrigin_mm)*H.taskToWorld;
    addtest('sensor_values_finite',all(isfinite(measured(:))),sum(~isfinite(measured(:))),0);
    % Cross-check raw sensor data against the CSV; do not use the old summary metrics.
    C=readtable(fullfile(runFolder,'circle_center_tracking.csv'));
    addtest('CSV_sample_count',height(C)==numel(t),height(C),numel(t));
    csvXYZ=[C.x_ee_mm C.y_ee_mm C.z_ee_mm];
    delta=max(abs(csvXYZ-measured),[],'all');
    addtest('CSV_matches_sensor',delta<1e-8,delta,1e-8);
    ref=interp1(tRef,xyz,t,'linear');e=measured-ref;
    mask=t>=2 & t<=14;
    report.circleInterval_s=[2 14];
    report.sensorSamples=numel(t);
    report.rmseXYZ_mm=sqrt(mean(e(mask,:).^2,1));
    report.rmsePosition_mm=sqrt(mean(sum(e(mask,:).^2,2)));
    report.maxPositionError_mm=max(vecnorm(e(mask,:),2,2));
    report.maxZDeviation_mm=max(abs(measured(mask,3)+300));
    report.maxRadialError_mm=max(abs(vecnorm(measured(mask,1:2),2,2)-25));
    addtest('tracking_regression_1mm',report.maxPositionError_mm<1,report.maxPositionError_mm,1);
    addtest('plane_regression_0p001mm',report.maxZDeviation_mm<0.001,report.maxZDeviation_mm,0.001);
    % The two ways of computing the vector-norm RMSE must give the same result.
    consistency=abs(report.rmsePosition_mm-norm(report.rmseXYZ_mm));
    addtest('RMSE_identity',consistency<1e-12,consistency,1e-12);
    report.status='passed';
catch ME
    report.status='failed';report.error=getReport(ME,'extended','hyperlinks','off');
    save_report();rethrow(ME);
end
save_report();disp(report);disp(struct2table(report.tests));
fprintf('CIRCLE MATLAB VERIFICATION PASS: %d/%d checks\n',sum([report.tests.passed]),numel(report.tests));

    function addtest(name,passed,value,limit)
        report.tests(end+1)=struct('name',name,'passed',logical(passed),'value',value,'limit',limit);
        assert(passed,'CircleVerify:Failed','Check failed: %s, value %.12g',name,value);
    end
    function save_report()
        save(fullfile(runFolder,'circle_verification.mat'),'report');
        writetable(struct2table(report.tests),fullfile(runFolder,'circle_verification_checks.csv'));
        fid=fopen(fullfile(runFolder,'circle_verification.json'),'w','n','UTF-8');
        c=onCleanup(@()fclose(fid)); %#ok<NASGU>
        fprintf(fid,'%s',jsonencode(report,PrettyPrint=true));
    end
end
