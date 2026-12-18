function REPLAY_HELIX_TRACKING(speed)
% Animated measured center trajectory, with an explicit simulation timestamp.
if nargin<1, speed=1; end
assert(speed>0);
folder=fileparts(mfilename('fullpath'));
S=load(fullfile(folder,'helix_tracking.mat'),'tracking'); P=S.tracking;
f=figure('Color','w','Name','End-effector center tracking');
plot3(P.reference_mm(:,1),P.reference_mm(:,2),P.reference_mm(:,3),'k--'); hold on;
trace=animatedline('Color',[0 .35 .9],'LineWidth',1.5);
tip=plot3(P.measured_mm(1,1),P.measured_mm(1,2),P.measured_mm(1,3),'ro','MarkerFaceColor','r');
grid on; axis equal; axis tight; view(40,24);
xlabel('Robot X (mm)'); ylabel('Robot Y (mm)'); zlabel('Robot Z (mm)');
legend('Reference','Measured center trace','Current center','Location','best');
for t=0:1/30*speed:P.time_s(end)
    if ~isgraphics(f), break; end
    xyz=interp1(P.time_s,P.measured_mm,t);
    addpoints(trace,xyz(1),xyz(2),xyz(3));
    set(tip,'XData',xyz(1),'YData',xyz(2),'ZData',xyz(3));
    title(sprintf('End-effector center | simulation time %.2f s',t));
    drawnow; pause(1/30);
end
end
