function tracking=PLOT_HELIX_TRACKING(showFigures)
% Plot measured physical Transform Sensor outputs, not an FK substitute.
if nargin<1, showFigures=true; end
folder=fileparts(mfilename('fullpath'));
S=load(fullfile(folder,'helix_result.mat'),'result'); R=S.result;
D=load(fullfile(folder,'helix_inputs.mat'),'H'); H=D.H;
x=R.get('X_sim_sensor'); y=R.get('Y_sim_sensor'); z=R.get('Z_sim_sensor');
t=x.Time(:);
world=[double(x.Data(:)),interp1(y.Time,double(y.Data(:)),t),interp1(z.Time,double(z.Data(:)),t)];
measured=(world-H.worldOrigin_mm)*H.taskToWorld;
reference=interp1(H.time_s,H.referenceTask_mm,t,'linear');
e=measured-reference; normError=vecnorm(e,2,2);
mask=t>=H.cfg.approach_s & t<=H.cfg.approach_s+H.cfg.helix_s;
tracking=struct('time_s',t,'reference_mm',reference,'measured_mm',measured,'world_mm',world,'error_mm',e,'errorNorm_mm',normError,'helixMask',mask);
tracking.rmseXYZ_mm=sqrt(mean(e(mask,:).^2,1));
tracking.maxErrorNorm_mm=max(normError(mask));
tracking.meanErrorNorm_mm=mean(normError(mask));
assert(all(isfinite(measured(:))) && abs(t(end)-H.time_s(end))<1e-8,'Incomplete or invalid measured trajectory');
tracking.homeError_mm=norm(measured(1,:)-reference(1,:));
fprintf('Center initial alignment error: %.9g mm\n',tracking.homeError_mm);
fprintf('Helix RMSE XYZ: %.6f %.6f %.6f mm\n',tracking.rmseXYZ_mm);
fprintf('Helix maximum position error: %.6f mm\n',tracking.maxErrorNorm_mm);
save(fullfile(folder,'helix_tracking.mat'),'tracking');
T=array2table([t reference measured e normError],'VariableNames',{'time_s','x_ref_mm','y_ref_mm','z_ref_mm','x_ee_mm','y_ee_mm','z_ee_mm','ex_mm','ey_mm','ez_mm','error_norm_mm'});
writetable(T,fullfile(folder,'helix_center_tracking.csv'));
vis='off'; if showFigures, vis='on'; end
f=figure('Visible',vis,'Color','w','Position',[100 100 1000 760]);
plot3(reference(mask,1),reference(mask,2),reference(mask,3),'k--','LineWidth',1.5); hold on;
plot3(measured(mask,1),measured(mask,2),measured(mask,3),'b-','LineWidth',1.2);
scatter3(measured(find(mask,1),1),measured(find(mask,1),2),measured(find(mask,1),3),50,'g','filled');
grid on; axis equal; view(40,24);
xlabel('Robot X (mm)'); ylabel('Robot Y (mm)'); zlabel('Robot Z (mm)');
title(sprintf('End-effector center: %.0f-turn helix, R = %.0f mm, pitch = %.0f mm',H.cfg.turns,H.cfg.radius_mm,H.cfg.pitch_mm));
legend('Reference','Simscape center sensor','Start','Location','best');
exportgraphics(f,fullfile(folder,'helix_3d_tracking.png'),'Resolution',160);
if ~showFigures, close(f); end
f=figure('Visible',vis,'Color','w','Position',[120 80 1100 900]);
tiledlayout(4,1);
labels={'X','Y','Z'};
for k=1:3
    nexttile; plot(t,reference(:,k),'k--',t,measured(:,k),'b-'); grid on;
    ylabel([labels{k} ' (mm)']); xline(H.cfg.approach_s,':'); xline(H.cfg.approach_s+H.cfg.helix_s,':');
    if k==1, title('End-effector center position vs simulation time'); legend('Reference','Measured center','Location','best'); end
end
nexttile; plot(t,normError,'r'); grid on; ylabel('Error norm (mm)'); xlabel('Simulation time (s)');
exportgraphics(f,fullfile(folder,'helix_xyz_vs_time.png'),'Resolution',160);
if ~showFigures, close(f); end
% Compare in the same physical world frame and retain all offsets explicitly.
assert(tracking.homeError_mm<0.1,'Center frame does not match robot/task frame at home');
assert(tracking.maxErrorNorm_mm<1,'Helix center tracking exceeds 1 mm; inspect frame/joint conventions');
fprintf('HELIX TRACKING VERIFIED: all data measured at the physical center frame\n');
end
