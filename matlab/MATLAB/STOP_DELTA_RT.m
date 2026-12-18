% STOP_DELTA_RT
if exist('DELTA_RT','var') && isa(DELTA_RT,'DeltaRobotRT')
    DELTA_RT.report();
    DELTA_RT.stop();
end
clear DELTA_RT
disp('DeltaRobot_RT stopped.')
