% START_DELTA_RT
% Start the realtime Delta digital twin independently of Simscape solver time.

if evalin('base','exist(''DELTA_RT'',''var'')')
    try
        oldObj = evalin('base','DELTA_RT');
        if isa(oldObj,'DeltaRobotRT')
            oldObj.stop();
        end
    catch
    end
    evalin('base','clear DELTA_RT');
end

DELTA_RT = DeltaRobotRT( ...
    'RenderHz',30, ...
    'BufferCapacity',60000);

assignin('base','DELTA_RT',DELTA_RT);

disp('Use: DELTA_RT.report()')
disp('Use: DELTA_RT.saveCSV("DeltaRobot_RT.csv")')
disp('Use: STOP_DELTA_RT')
