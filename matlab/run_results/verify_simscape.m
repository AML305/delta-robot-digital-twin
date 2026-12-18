root=fileparts(fileparts(mfilename('fullpath')));
out=fullfile(root,'run_results');
project=fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1','RobotDelta_FINAL_20261003');
addpath(fullfile(project,'MATLAB'));
diary(fullfile(out,'verification.log'));
try
S=load(fullfile(out,'simscape_plant_result.mat'));
R=S.result;
fprintf('Saved simulation outputs:\n'); disp(R.who);
assert(abs(R.tout(end)-2)<1e-9 && abs(R.tout(1))<1e-9,'Incomplete simulation');
fprintf('PASS: simulation completed from 0 to 2 seconds\n');
report=struct();
fig=figure('Visible','off','Color','w');
tiledlayout(3,1);
for k=1:3
    q=R.get(sprintf('q%d_sim',k));
    t=q.Time(:); y=double(q.Data(:));
    assert(all(isfinite(y)) && all(diff(t)>0),'Invalid joint output');
    expected=-deg2rad(2)*(1-cos(pi*t));
    % Saved converters use a second-order input filter with tau=0.001 s.
    % Independently integrate two first-order stages at tight tolerances.
    tau=0.001;
    [~,states]=ode15s(@(tt,xx)[(-deg2rad(2)*(1-cos(pi*tt))-xx(1))/tau;(xx(1)-xx(2))/tau],t,[0;0],odeset('RelTol',1e-10,'AbsTol',1e-12));
    filtered=states(:,2);
    e=y-expected;
    report.maxFilteredErrorRad(k)=max(abs(y-filtered));
    report.maxJointErrorRad(k)=max(abs(e));
    report.rmseJointRad(k)=sqrt(mean(e.^2));
    fprintf('Joint %d: %d samples, raw max error %.12g rad (%.12g deg), filtered-reference max error %.12g rad\n',k,numel(t),max(abs(e)),rad2deg(max(abs(e))),report.maxFilteredErrorRad(k));
    nexttile; plot(t,rad2deg(expected),'k--',t,rad2deg(filtered),'r:',t,rad2deg(y),'b-'); grid on;
    ylabel(sprintf('q%d (deg)',k));
    if k==1, title('Simscape verification: input, filtered reference, measured angle'); legend('Input','Filtered reference','Simscape'); end
end
xlabel('Time (s)');
exportgraphics(fig,fullfile(out,'verification_joint_tracking.png'),'Resolution',150);
close(fig);
assert(all(report.maxFilteredErrorRad<1e-4),'Filtered-reference tracking exceeds 0.0001 rad');
fprintf('PASS: filtered-reference tracking errors below 0.0001 rad; raw-input lag reported separately\n');
angles=[0 0 0;10 10 10;-20 -10 5;20 25 18;-40 -40 -40];
for k=1:size(angles,1)
    a=angles(k,:);
    [x,y,z]=Delta_Forward_Kinematics(a(1),a(2),a(3));
    [b,c,d]=Delta_Inverse_Kinematics(x,y,z);
    report.ikErrorDeg(k)=max(abs([b c d]-a));
    assert(report.ikErrorDeg(k)<1e-6,'FK/IK mismatch');
    q=deg2rad(a);
    [J,~,~,~,valid,singular]=Delta_Analytical_Jacobian(q(1),q(2),q(3));
    assert(valid && ~singular && all(isfinite(J(:))));
    numeric=zeros(3);
    h=1e-6;
    for j=1:3
        qp=q; qm=q; qp(j)=qp(j)+h; qm(j)=qm(j)-h;
        ap=rad2deg(qp); am=rad2deg(qm);
        [xp,yp,zp]=Delta_Forward_Kinematics(ap(1),ap(2),ap(3));
        [xm,ym,zm]=Delta_Forward_Kinematics(am(1),am(2),am(3));
        numeric(:,j)=([xp;yp;zp]-[xm;ym;zm])/(2*h);
    end
    report.jacobianRelativeError(k)=norm(J-numeric,'fro')/max(1,norm(numeric,'fro'));
    assert(report.jacobianRelativeError(k)<1e-5,'Jacobian mismatch');
end
fprintf('PASS: FK/IK 5/5; maximum error %.12g degrees\n',max(report.ikErrorDeg));
fprintf('PASS: analytical Jacobian vs finite differences 5/5; max relative error %.12g\n',max(report.jacobianRelativeError));
report.passed=true;
save(fullfile(out,'verification_report.mat'),'report');
fprintf('VERIFICATION PASS\n');
catch ME
    fprintf('VERIFICATION FAILED:\n%s\n',getReport(ME,'extended','hyperlinks','off'));
    diary off;
    rethrow(ME);
end
diary off;
