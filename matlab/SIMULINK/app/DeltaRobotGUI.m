classdef DeltaRobotGUI < matlab.apps.AppBase

    % Properties that correspond to app components
    properties (Access = public)
        DeltaRobotSimulationUIFigure  matlab.ui.Figure
        TabGroup                      matlab.ui.container.TabGroup
        KinematicsTab                   matlab.ui.container.Tab
        INVERSEKINEMATICSPanel        matlab.ui.container.Panel
        MoveIKButton                  matlab.ui.control.Button
        numTheta3_out                 matlab.ui.control.NumericEditField
        numTheta2_out                 matlab.ui.control.NumericEditField
        numTheta1_out                 matlab.ui.control.NumericEditField
        degLabel_6                    matlab.ui.control.Label
        degLabel_5                    matlab.ui.control.Label
        degLabel_4                    matlab.ui.control.Label
        JointAnglesLabel              matlab.ui.control.Label
        CALCULATEIKButton             matlab.ui.control.Button
        numZin                        matlab.ui.control.NumericEditField
        numYin                        matlab.ui.control.NumericEditField
        numXin                        matlab.ui.control.NumericEditField
        ZmmLabel_3                    matlab.ui.control.Label
        YmmLabel_3                    matlab.ui.control.Label
        XmmLabel_3                    matlab.ui.control.Label
        TargetPositionLabel           matlab.ui.control.Label
        FORWARDKINEMATICSPanel        matlab.ui.container.Panel
        MoveFKButton                  matlab.ui.control.Button
        numZ                          matlab.ui.control.NumericEditField
        numY                          matlab.ui.control.NumericEditField
        numX                          matlab.ui.control.NumericEditField
        ZmmLabel                      matlab.ui.control.Label
        YmmLabel                      matlab.ui.control.Label
        XmmLabel                      matlab.ui.control.Label
        EndEffectorPositionLabel      matlab.ui.control.Label
        CALCULATEFKButton             matlab.ui.control.Button
        numTheta3                     matlab.ui.control.NumericEditField
        numTheta2                     matlab.ui.control.NumericEditField
        numTheta1                     matlab.ui.control.NumericEditField
        degLabel_3                    matlab.ui.control.Label
        degLabel_2                    matlab.ui.control.Label
        degLabel                      matlab.ui.control.Label
        JointAngleInputLabel          matlab.ui.control.Label
        SimulationTab                    matlab.ui.container.Tab
        ResultsPanel                        matlab.ui.container.Panel
        ThetaAxes                     matlab.ui.control.UIAxes
        TrajectoryAxes                matlab.ui.control.UIAxes
        SimControlPanel              matlab.ui.container.Panel
        ResetButton                   matlab.ui.control.Button
        StopButton                    matlab.ui.control.Button
        StartButton                   matlab.ui.control.Button
        TrajectoryParamsPanel                 matlab.ui.container.Panel
        RunButton                     matlab.ui.control.Button
        TrajectoryDropDown            matlab.ui.control.DropDown
        TrajectoryTypeDropDownLabel           matlab.ui.control.Label
        LengthEditField               matlab.ui.control.NumericEditField
        SizeLmmLabel             matlab.ui.control.Label
        HeightEditField               matlab.ui.control.NumericEditField
        HeightHmmLabel               matlab.ui.control.Label
        UIAxes                        matlab.ui.control.UIAxes
        COMMUNICATIONTab              matlab.ui.container.Tab
        StopRobotButton               matlab.ui.control.Button
        PacketTextArea                matlab.ui.control.TextArea
        DataPreviewLabel              matlab.ui.control.Label
        FeedbackTextArea              matlab.ui.control.TextArea
        FeedbackTextAreaLabel         matlab.ui.control.Label
        SendButton                    matlab.ui.control.Button
        ModeButtonGroup               matlab.ui.container.ButtonGroup
        TrajectoryButton              matlab.ui.control.RadioButton
        IKButton                      matlab.ui.control.RadioButton
        FKButton                      matlab.ui.control.RadioButton
        DISCONNECTButton              matlab.ui.control.Button
        CONNECTButton                 matlab.ui.control.Button
        StatusLabel                   matlab.ui.control.Label
        BaudDropDown                  matlab.ui.control.DropDown
        BaudrateDropDownLabel         matlab.ui.control.Label
        COMDropDown                   matlab.ui.control.DropDown
        COMPORTDropDownLabel          matlab.ui.control.Label
        MANUALCONTROLJOGTab           matlab.ui.container.Tab
        CurrentPositionPanel          matlab.ui.container.Panel
        degLabel_9                    matlab.ui.control.Label
        degLabel_8                    matlab.ui.control.Label
        degLabel_7                    matlab.ui.control.Label
        mmLabel_3                     matlab.ui.control.Label
        mmLabel_2                     matlab.ui.control.Label
        mmLabel                       matlab.ui.control.Label
        CurrentTheta3EditField        matlab.ui.control.NumericEditField
        CurrentTheta2EditField        matlab.ui.control.NumericEditField
        CurrentTheta1EditField        matlab.ui.control.NumericEditField
        Theta3Label                   matlab.ui.control.Label
        Theta2Label                   matlab.ui.control.Label
        Theta1Label                   matlab.ui.control.Label
        JointLabel                    matlab.ui.control.Label
        CurrentZEditField             matlab.ui.control.NumericEditField
        CurrentYEditField             matlab.ui.control.NumericEditField
        CurrentXEditField             matlab.ui.control.NumericEditField
        ZLabel                        matlab.ui.control.Label
        YLabel                        matlab.ui.control.Label
        XLabel                        matlab.ui.control.Label
        CartesianLabel                matlab.ui.control.Label
        JogPanel                      matlab.ui.container.Panel
        JogSwitch                     matlab.ui.control.Switch
        JOGSwitchLabel                matlab.ui.control.Label
        Theta3MinusButton             matlab.ui.control.StateButton
        Theta2MinusButton             matlab.ui.control.StateButton
        Theta1MinusButton             matlab.ui.control.StateButton
        Theta3PlusButton              matlab.ui.control.StateButton
        Theta2PlusButton              matlab.ui.control.StateButton
        Theta1PlusButton              matlab.ui.control.StateButton
        ZMinusButton                  matlab.ui.control.StateButton
        YMinusButton                  matlab.ui.control.StateButton
        XMinusButton                  matlab.ui.control.StateButton
        ZPlusButton                   matlab.ui.control.StateButton
        YPlusButton                   matlab.ui.control.StateButton
        XPlusButton                   matlab.ui.control.StateButton
        JogStopButton                 matlab.ui.control.Button
        JogHomeButton                 matlab.ui.control.Button
        JOINTLabel                    matlab.ui.control.Label
        XYZLabel                      matlab.ui.control.Label
        JogStepEditField              matlab.ui.control.NumericEditField
        mmXYZdegJOINTLabel            matlab.ui.control.Label
        JogModeSwitch                 matlab.ui.control.Switch
        MODELabel                     matlab.ui.control.Label
        DELTAROBOTSIMULATIONLabel     matlab.ui.control.Label
        Image2                        matlab.ui.control.Image
        Image                         matlab.ui.control.Image
    end

properties (Access = private)

%% ==========================================================
% SIMULATION
%% ==========================================================
ModelName string = "banDiChuyen_tichhop1"
IsInitialized logical = false
IsSimulationFinished logical = false

%% ==========================================================
% UART
%% ==========================================================
SerialObj
IsConnected logical = false
LastPacket string = ""
LastThetaSent double = [999 999 999]

%% ==========================================================
% ROBOT STATE
%% ==========================================================
RobotState string = "IDLE"
EmergencyStop logical = false

CurrentXYZ double = [0 0 0]
CurrentTheta double = [0 0 0]
CurrentX double = 0
CurrentY double = 0
CurrentZ double = 0
CurrentTheta1 double = 0
CurrentTheta2 double = 0
CurrentTheta3 double = 0

TargetXYZ double = [0 0 0]
TargetTheta double = [0 0 0]
CommandXYZ double = [0 0 0]
CommandTheta double = [0 0 0]

%% ==========================================================
% HOME
%% ==========================================================
HomeRunning logical = false
HomeTheta double = [0 0 0]
HomeXYZ double = [0 0 0]
HomeSpeed double = 20
HomeTolerance double = 0.20

%% ==========================================================
% WORKSPACE LIMITS
%% ==========================================================
ThetaMin double = -50
ThetaMax double = 30
Zmin double = -430
Zmax double = -170
Rmax double = 200

%% ==========================================================
% ACTUAL FEEDBACK
%% ==========================================================
ActualFeedbackReceived logical = false
ActualTrajectoryXYZ double = zeros(0,3)

%% ==========================================================
% JOG
%% ==========================================================
JogTimer timer
JogEnable logical = false
JogRunning logical = false
JogBusy logical = false
JogMode string = "XYZ"
JogDirection string = ""
JogAxis string = ""
JogLinearSpeed double = 20
JogJointSpeed double = 20
JogPeriod double = 0.02
JogPeriodCount double = 0

%% ==========================================================
% TRAJECTORY WORKING COPY
%% ==========================================================
TrajectoryReady logical = false
TrajectoryType string = ""
TrajectoryHeight double = 0
TrajectoryLength double = 0
TrajectoryXYZ double = zeros(0,3)
TrajectoryTheta double = zeros(0,3)
TrajectoryTime double = zeros(0,1)
TrajectoryDuration double = 0

%% ==========================================================
% TIME-BASED TRAJECTORY PARAMETERS
%% ==========================================================
TrajectorySendPeriod double = 0.02
TrajectorySamplePeriod double = 0.02
TrajectoryApproachMoveTime double = 3.0
TrajectoryDescentTime double = 1.5
TrajectoryApproachClearance double = 10.0
TrajectoryCornerHoldTime double = 0.0
TrajectoryHomeHoldTime double = 0.30
TrajectoryApproachHoldTime double = 0.20
TrajectoryStartHoldTime double = 0.50
TrajectoryEndHoldTime double = 2.00

%% ==========================================================
% TRAJECTORY SPEED CONTROL
% Applies to Triangle and Square only.
%% ==========================================================
TrajectorySpeedScale double = 1.0
TrajectorySpeedMin double = 0.50
TrajectorySpeedMax double = 2.00
TrajectorySpeedStep double = 0.25
TrajectoryPolygonPointsPerEdge double = 30

%% ==========================================================
% SAVED TRAJECTORY - IMMUTABLE CACHE
%% ==========================================================
SavedTrajectoryType string = ""
SavedTrajectoryH double = NaN
SavedTrajectoryL double = NaN
SavedTrajectorySamplePeriod double = NaN
SavedTrajectoryBasePeriod double = NaN
SavedTrajectorySpeedScale double = NaN

% Runtime-created controls. These are intentionally private so the
% original App Designer layout model remains compatible.
TrajectorySpeedDownButton = []
TrajectorySpeedLabel = []
TrajectorySpeedUpButton = []
SavedTrajectoryXYZ double = zeros(0,3)
SavedTrajectoryTheta double = zeros(0,3)
SavedTrajectoryTime double = zeros(0,1)
SavedStartXYZ double = zeros(0,3)
SavedStartTheta double = zeros(0,3)
SavedApproachXYZ double = zeros(0,3)
SavedApproachTheta double = zeros(0,3)

%% ==========================================================
% TRAJECTORY EXECUTION DATA
%% ==========================================================
TrajectoryStreamTheta double = zeros(0,3)
TrajectoryStreamTime double = zeros(0,1)
TrajectoryStreamPhase string = strings(0,1)
TrajectoryIndex double = 1
TrajectoryPhase string = "IDLE"
PreviousTrajectoryPhase string = ""
TrajectoryRunning logical = false
TrajectoryBusy logical = false
TrajectoryTimer timer

%% ==========================================================
% DISPLAY / LOG THROTTLING
%% ==========================================================
CommandTrajectoryLine = []
ActualTrajectoryLine = []
TrajectoryFeedbackCounter double = 0
TrajectoryGUIUpdateStride double = 5
TrajectoryLogStride double = 50

%% ==========================================================
% ENDPOINT CHECK
%% ==========================================================
TrajectoryEndpointThetaTolerance double = 0.25
TrajectoryEndpointXYZTolerance double = 0.75

end

    methods (Access = private)

        function PlotTheta(app,t,th1,th2,th3)
            if isempty(t) || isempty(th1) || isempty(th2) || isempty(th3)
                return;
            end

            t = t(:);
            th1 = th1(:);
            th2 = th2(:);
            th3 = th3(:);

            if any([numel(th1),numel(th2),numel(th3)] ~= numel(t))
                error('Time and joint angle data have different sizes.');
            end

            cla(app.ThetaAxes,'reset');
            plot(app.ThetaAxes,t,th1,'r','LineWidth',2,'DisplayName','Theta1');
            hold(app.ThetaAxes,'on');
            plot(app.ThetaAxes,t,th2,'g','LineWidth',2,'DisplayName','Theta2');
            plot(app.ThetaAxes,t,th3,'b','LineWidth',2,'DisplayName','Theta3');
            hold(app.ThetaAxes,'off');
            grid(app.ThetaAxes,'on');
            box(app.ThetaAxes,'on');
            xlabel(app.ThetaAxes,'Time (s)');
            ylabel(app.ThetaAxes,'Joint Angle (deg)');
            title(app.ThetaAxes,'Joint Angles');
            legend(app.ThetaAxes,'show','Location','best');
            axis(app.ThetaAxes,'tight');
        end

        function PlotTrajectory(app,x,y,z)
            if isempty(x) || isempty(y) || isempty(z)
                return;
            end

            x = x(:); y = y(:); z = z(:);
            if numel(x) ~= numel(y) || numel(x) ~= numel(z)
                error('Trajectory X, Y, Z data have different sizes.');
            end
            if any(~isfinite([x;y;z]))
                error('Trajectory data contains NaN or Inf.');
            end

            cla(app.TrajectoryAxes,'reset');
            hold(app.TrajectoryAxes,'on');
            app.CommandTrajectoryLine = plot3(app.TrajectoryAxes,x,y,z,...
                'b--','LineWidth',1.5,'DisplayName','Reference trajectory');
            app.ActualTrajectoryLine = animatedline(app.TrajectoryAxes,...
                'Color',[1 0 0],'LineWidth',2,'DisplayName','Actual trajectory');
            app.ActualTrajectoryXYZ = zeros(0,3);
            app.TrajectoryFeedbackCounter = 0;
            grid(app.TrajectoryAxes,'on');
            box(app.TrajectoryAxes,'on');
            xlabel(app.TrajectoryAxes,'X (mm)');
            ylabel(app.TrajectoryAxes,'Y (mm)');
            zlabel(app.TrajectoryAxes,'Z (mm)');
            title(app.TrajectoryAxes,'End-Effector Trajectory');
            axis(app.TrajectoryAxes,'equal');
            view(app.TrajectoryAxes,3);
            legend(app.TrajectoryAxes,'show','Location','best');
            hold(app.TrajectoryAxes,'off');
        end

        function AddActualTrajectoryPoint(app,x,y,z)
            if ~app.TrajectoryRunning || any(~isfinite([x y z]))
                return;
            end

            app.ActualTrajectoryXYZ(end+1,:) = [x y z];
            try
                if ~isempty(app.ActualTrajectoryLine) && isgraphics(app.ActualTrajectoryLine)
                    addpoints(app.ActualTrajectoryLine,x,y,z);
                end
            catch
            end
        end

        function AppendLog(app,msg)
            try
                stamp = datestr(now,'HH:MM:SS');
                old = app.FeedbackTextArea.Value;
                if ischar(old)
                    old = {old};
                elseif isstring(old)
                    old = cellstr(old);
                elseif isempty(old)
                    old = {};
                end
                old{end+1} = sprintf('%s   %s',stamp,char(string(msg)));
                if numel(old) > 200
                    old = old(end-199:end);
                end
                app.FeedbackTextArea.Value = old;
                drawnow limitrate nocallbacks;
            catch
            end
        end

        function packet = BuildPacket(app)
            packet = "";
            if isempty(app.ModeButtonGroup.SelectedObject)
                return;
            end

            mode = upper(strtrim(string(app.ModeButtonGroup.SelectedObject.Text)));
            switch mode
                case "FK"
                    packet = sprintf('FK,%.2f,%.2f,%.2f',...
                        app.numTheta1.Value,app.numTheta2.Value,app.numTheta3.Value);
                case "IK"
                    packet = sprintf('IK,%.2f,%.2f,%.2f',...
                        app.numXin.Value,app.numYin.Value,app.numZin.Value);
                case "TRAJECTORY"
                    packet = "";
            end
        end

        function CloseApp(app)
            try
                if bdIsLoaded(app.ModelName)
                    set_param(app.ModelName,'SimulationCommand','stop');
                end
            catch
            end

            StopTrajectoryRobot(app,false);
            StopJog(app);
            app.HomeRunning = false;

            try
                if ~isempty(app.TrajectoryTimer)
                    for k = 1:numel(app.TrajectoryTimer)
                        if isvalid(app.TrajectoryTimer(k))
                            if string(app.TrajectoryTimer(k).Running) == "on"
                                stop(app.TrajectoryTimer(k));
                            end
                            delete(app.TrajectoryTimer(k));
                        end
                    end
                end
            catch
            end

            try
                if ~isempty(app.JogTimer)
                    for k = 1:numel(app.JogTimer)
                        if isvalid(app.JogTimer(k))
                            if string(app.JogTimer(k).Running) == "on"
                                stop(app.JogTimer(k));
                            end
                            delete(app.JogTimer(k));
                        end
                    end
                end
            catch
            end

            try
                if ~isempty(app.SerialObj)
                    try
                        configureCallback(app.SerialObj,'off');
                    catch
                    end
                    try
                        flush(app.SerialObj);
                    catch
                    end
                    try
                        delete(app.SerialObj);
                    catch
                    end
                end
            catch
            end

            app.SerialObj = [];
            app.IsConnected = false;
            app.TrajectoryRunning = false;
            app.JogRunning = false;
            app.HomeRunning = false;
        end


        function CreateTrajectorySpeedControls(app)
            % Runtime creation keeps the original App Designer appModel
            % intact while adding speed controls to the simulation panel.
            try
                if isempty(app.TrajectorySpeedDownButton) || ...
                        ~isvalid(app.TrajectorySpeedDownButton)
                    app.TrajectorySpeedDownButton = ...
                        uibutton(app.TrajectoryParamsPanel,'push');
                    app.TrajectorySpeedDownButton.ButtonPushedFcn = ...
                        createCallbackFcn(app,...
                        @TrajectorySpeedDownButtonPushed,true);
                    app.TrajectorySpeedDownButton.BackgroundColor = [1 1 0];
                    app.TrajectorySpeedDownButton.FontSize = 16;
                    app.TrajectorySpeedDownButton.FontWeight = 'bold';
                    app.TrajectorySpeedDownButton.Position = [159 82 40 30];
                    app.TrajectorySpeedDownButton.Text = '-';
                end

                if isempty(app.TrajectorySpeedLabel) || ...
                        ~isvalid(app.TrajectorySpeedLabel)
                    app.TrajectorySpeedLabel = uilabel(app.TrajectoryParamsPanel);
                    app.TrajectorySpeedLabel.HorizontalAlignment = 'center';
                    app.TrajectorySpeedLabel.FontSize = 13;
                    app.TrajectorySpeedLabel.FontWeight = 'bold';
                    app.TrajectorySpeedLabel.FontColor = [0 0 1];
                    app.TrajectorySpeedLabel.Position = [205 86 50 22];
                    app.TrajectorySpeedLabel.Text = '1.00x';
                end

                if isempty(app.TrajectorySpeedUpButton) || ...
                        ~isvalid(app.TrajectorySpeedUpButton)
                    app.TrajectorySpeedUpButton = ...
                        uibutton(app.TrajectoryParamsPanel,'push');
                    app.TrajectorySpeedUpButton.ButtonPushedFcn = ...
                        createCallbackFcn(app,...
                        @TrajectorySpeedUpButtonPushed,true);
                    app.TrajectorySpeedUpButton.BackgroundColor = [0 1 1];
                    app.TrajectorySpeedUpButton.FontSize = 16;
                    app.TrajectorySpeedUpButton.FontWeight = 'bold';
                    app.TrajectorySpeedUpButton.Position = [261 82 40 30];
                    app.TrajectorySpeedUpButton.Text = '+';
                end
            catch ME
                warning('DeltaRobotGUI:SpeedControls',...
                    'Cannot create trajectory speed controls: %s',ME.message);
            end
        end

        function InitializeGUI(app)
            app.RunButton.Enable = 'off';
            app.StopButton.Enable = 'off';
            app.ResetButton.Enable = 'off';
            app.StartButton.Enable = 'on';
            app.HeightEditField.Enable = 'off';
            app.LengthEditField.Enable = 'off';
            app.TrajectoryDropDown.Enable = 'off';
            app.TrajectorySpeedDownButton.Enable = 'off';
            app.TrajectorySpeedUpButton.Enable = 'off';
            app.TrajectorySpeedLabel.Text = '1.00x';
            app.PacketTextArea.Value = {''};
            app.FeedbackTextArea.Value = {''};
            cla(app.ThetaAxes,'reset');
            cla(app.TrajectoryAxes,'reset');
        end

        function ReceiveUART(app)
            if ~app.IsConnected || isempty(app.SerialObj)
                return;
            end

            try
                if app.SerialObj.NumBytesAvailable <= 0
                    return;
                end
                msg = strtrim(string(readline(app.SerialObj)));
            catch
                return;
            end

            if ismissing(msg) || strlength(msg) == 0
                return;
            end

            try
                data = split(msg,",");
                cmd = upper(strtrim(data(1)));
                isPositionPacket = any(cmd == ["POS","ACT","FEEDBACK"]);

                if ~isPositionPacket
                    app.PacketTextArea.Value = {char(msg)};
                    AppendLog(app,"RX : " + msg);
                elseif ~app.TrajectoryRunning
                    app.PacketTextArea.Value = {char(msg)};
                end

                switch cmd
                    case {"POS","ACT","FEEDBACK"}
                        if numel(data) < 4
                            AppendLog(app,'RX ERROR : Position packet invalid.');
                            return;
                        end

                        theta = [str2double(strtrim(data(2))),...
                                 str2double(strtrim(data(3))),...
                                 str2double(strtrim(data(4)))];
                        if any(~isfinite(theta))
                            AppendLog(app,'RX ERROR : Invalid theta feedback.');
                            return;
                        end

                        [x,y,z] = Delta_Forward_Kinematics(theta(1),theta(2),theta(3));
                        UpdateCurrentState(app,x,y,z,theta(1),theta(2),theta(3));
                        app.ActualFeedbackReceived = true;
                        AddActualTrajectoryPoint(app,x,y,z);

                        app.TrajectoryFeedbackCounter = app.TrajectoryFeedbackCounter + 1;
                        stride = max(1,round(app.TrajectoryGUIUpdateStride));
                        if ~app.TrajectoryRunning || mod(app.TrajectoryFeedbackCounter,stride) == 0
                            app.PacketTextArea.Value = {char(msg)};
                            drawnow limitrate nocallbacks;
                        end

                    case "READY"
                        if ~app.TrajectoryRunning && ~app.JogRunning
                            app.RobotState = "IDLE";
                        end
                    case "BUSY"
                        if ~app.TrajectoryRunning
                            app.RobotState = "BUSY";
                        end
                    case "IDLE"
                        if ~app.TrajectoryRunning && ~app.JogRunning
                            app.RobotState = "IDLE";
                        end
                    case "HOMEOK"
                        AppendLog(app,'HOMEOK received - trajectory does not wait for it.');
                    case "DONE"
                        if ~app.TrajectoryRunning
                            app.RobotState = "IDLE";
                        end
                    case {"STOP","STOPPED"}
                        if app.JogRunning
                            StopJog(app);
                        end
                        if ~app.TrajectoryRunning
                            app.RobotState = "IDLE";
                        end
                    case "ERROR_UNKNOWN_CMD"
                        app.RobotState = "ERROR";
                        AppendLog(app,'STM32 ERROR : Unknown command.');
                    case "ERROR"
                        app.RobotState = "ERROR";
                        if numel(data) >= 2
                            AppendLog(app,"STM32 ERROR : " + join(data(2:end),","));
                        else
                            AppendLog(app,'STM32 ERROR');
                        end
                    case {"OK"}
                        % No further handling needed.
                    otherwise
                        AppendLog(app,"UNKNOWN RX : " + msg);
                end
            catch ME
                AppendLog(app,"UART RECEIVE ERROR : " + string(ME.message));
            end
        end

        function [theta,ok,errorMessage] = CalculateTrajectoryIK(app,xyz)
            theta = zeros(0,3);
            ok = false;
            errorMessage = "";

            if isempty(xyz) || size(xyz,2) ~= 3
                errorMessage = "XYZ must be an N x 3 matrix.";
                return;
            end
            if any(~isfinite(xyz),'all')
                errorMessage = "XYZ contains NaN or Inf.";
                return;
            end

            theta = zeros(size(xyz,1),3);
            for i = 1:size(xyz,1)
                x = xyz(i,1); y = xyz(i,2); z = xyz(i,3);
                if z < app.Zmin || z > app.Zmax
                    errorMessage = sprintf('Point %d exceeds the Z limits.',i);
                    theta = zeros(0,3);
                    return;
                end
                if hypot(x,y) > app.Rmax
                    errorMessage = sprintf('Point %d exceeds the working radius.',i);
                    theta = zeros(0,3);
                    return;
                end

                try
                    [t1,t2,t3] = Delta_Inverse_Kinematics(x,y,z);
                catch ME
                    errorMessage = sprintf('IK error at point %d: %s',i,ME.message);
                    theta = zeros(0,3);
                    return;
                end

                q = [t1 t2 t3];
                if any(~isfinite(q))
                    errorMessage = sprintf('IK has no solution at point %d.',i);
                    theta = zeros(0,3);
                    return;
                end
                if any(q < app.ThetaMin) || any(q > app.ThetaMax)
                    errorMessage = sprintf('Point %d exceeds the joint limits: [%.3f %.3f %.3f].',...
                        i,q(1),q(2),q(3));
                    theta = zeros(0,3);
                    return;
                end
                theta(i,:) = q;
            end

            ok = true;
        end

        function ResetTrajectoryExecutionState(app)
            app.TrajectoryStreamTheta = zeros(0,3);
            app.TrajectoryStreamTime = zeros(0,1);
            app.TrajectoryStreamPhase = strings(0,1);
            app.TrajectoryIndex = 1;
            app.TrajectoryPhase = "IDLE";
            app.PreviousTrajectoryPhase = "";
            app.TrajectoryRunning = false;
            app.TrajectoryBusy = false;
            app.LastPacket = "";
            app.LastThetaSent = [999 999 999];
            app.TrajectoryFeedbackCounter = 0;
        end

        function s = QuinticBlend(app,u) %#ok<INUSD>
            u = double(u);
            if any(~isfinite(u),'all')
                error('Interpolation value contains NaN or Inf.');
            end
            u = max(0,min(1,u));
            s = 10*u.^3 - 15*u.^4 + 6*u.^5;
            s(u <= 0) = 0;
            s(u >= 1) = 1;
        end

        function StartJog(app,direction)
            direction = upper(strtrim(string(direction)));
            validDirections = ["X+","X-","Y+","Y-","Z+","Z-",...
                               "T1+","T1-","T2+","T2-","T3+","T3-"];
            if ~app.JogEnable || ~any(direction == validDirections)
                TurnOffAllJogButtons(app);
                return;
            end
            if app.EmergencyStop || app.TrajectoryRunning
                TurnOffAllJogButtons(app);
                AppendLog(app,'JOG BLOCKED : Robot is not available.');
                return;
            end

            if isempty(app.JogTimer) || numel(app.JogTimer) ~= 1 || ~isvalid(app.JogTimer)
                CreateJogTimer(app);
            end
            if isempty(app.JogTimer) || ~isvalid(app.JogTimer)
                AppendLog(app,'JOG ERROR : Cannot create Jog Timer.');
                return;
            end

            app.JogDirection = direction;
            app.JogRunning = true;
            app.JogBusy = false;
            app.JogPeriodCount = 0;
            app.RobotState = "JOG";
            SetJogButtonState(app,direction);

            try
                if string(app.JogTimer.Running) == "off"
                    start(app.JogTimer);
                end
                AppendLog(app,"Jog Start : " + direction);
            catch ME
                app.JogRunning = false;
                app.RobotState = "ERROR";
                TurnOffAllJogButtons(app);
                AppendLog(app,"START JOG TIMER ERROR : " + string(ME.message));
            end
        end

        function StopJog(app)
            wasRunning = app.JogRunning || app.HomeRunning;
            try
                if ~isempty(app.JogTimer) && isvalid(app.JogTimer) && ...
                        string(app.JogTimer.Running) == "on"
                    stop(app.JogTimer);
                end
            catch ME
                AppendLog(app,"STOP JOG TIMER ERROR : " + string(ME.message));
            end

            app.JogRunning = false;
            app.JogBusy = false;
            app.JogDirection = "";
            app.JogAxis = "";
            app.JogPeriodCount = 0;
            app.LastPacket = "";
            app.LastThetaSent = [999 999 999];
            if app.TrajectoryRunning
                app.RobotState = "TRAJECTORY";
            elseif app.HomeRunning
                app.RobotState = "HOME";
            else
                app.RobotState = "IDLE";
            end
            TurnOffAllJogButtons(app);
            if wasRunning
                AppendLog(app,'Jog Stop');
            end
        end

        function TurnOffAllJogButtons(app)
            buttons = {app.XPlusButton,app.XMinusButton,app.YPlusButton,app.YMinusButton,...
                app.ZPlusButton,app.ZMinusButton,app.Theta1PlusButton,app.Theta1MinusButton,...
                app.Theta2PlusButton,app.Theta2MinusButton,app.Theta3PlusButton,app.Theta3MinusButton};
            for k = 1:numel(buttons)
                try
                    buttons{k}.Value = false;
                catch
                end
            end
        end

        function UpdateJogPosition(app)
            if ~app.JogRunning || app.EmergencyStop
                if app.EmergencyStop
                    StopJog(app);
                end
                return;
            end

            dt = app.JogPeriod;
            x = app.CurrentX; y = app.CurrentY; z = app.CurrentZ;
            theta1 = app.CurrentTheta1;
            theta2 = app.CurrentTheta2;
            theta3 = app.CurrentTheta3;

            switch upper(string(app.JogMode))
                case "XYZ"
                    step = app.JogLinearSpeed*dt;
                    switch app.JogDirection
                        case "X+", x = x + step;
                        case "X-", x = x - step;
                        case "Y+", y = y + step;
                        case "Y-", y = y - step;
                        case "Z+", z = z + step;
                        case "Z-", z = z - step;
                        otherwise, return;
                    end
                    if ~CheckWorkspace(app,x,y,z)
                        StopJog(app);
                        return;
                    end
                    try
                        [theta1,theta2,theta3] = Delta_Inverse_Kinematics(x,y,z);
                    catch
                        AppendLog(app,'Inverse Kinematics Error');
                        StopJog(app);
                        return;
                    end
                    if any(~isfinite([theta1 theta2 theta3])) || ...
                            ~CheckJointLimit(app,theta1,theta2,theta3)
                        StopJog(app);
                        return;
                    end

                case "JOINT"
                    step = app.JogJointSpeed*dt;
                    switch app.JogDirection
                        case "T1+", theta1 = theta1 + step;
                        case "T1-", theta1 = theta1 - step;
                        case "T2+", theta2 = theta2 + step;
                        case "T2-", theta2 = theta2 - step;
                        case "T3+", theta3 = theta3 + step;
                        case "T3-", theta3 = theta3 - step;
                        otherwise, return;
                    end
                    if ~CheckJointLimit(app,theta1,theta2,theta3)
                        StopJog(app);
                        return;
                    end
                    try
                        [x,y,z] = Delta_Forward_Kinematics(theta1,theta2,theta3);
                    catch
                        AppendLog(app,'Forward Kinematics Error');
                        StopJog(app);
                        return;
                    end
                    if ~CheckWorkspace(app,x,y,z)
                        StopJog(app);
                        return;
                    end
                otherwise
                    StopJog(app);
                    return;
            end

            UpdateCurrentState(app,x,y,z,theta1,theta2,theta3);
            if app.IsConnected
                SendJogUART(app);
            end
        end

        function UpdateHomePosition(app)
            if ~app.HomeRunning
                return;
            end

            theta = app.CurrentTheta;
            if numel(theta) ~= 3 || any(~isfinite(theta))
                theta = app.HomeTheta;
            end
            err = app.HomeTheta-theta;

            if max(abs(err)) <= app.HomeTolerance
                theta = app.HomeTheta;
                [x,y,z] = Delta_Forward_Kinematics(theta(1),theta(2),theta(3));
                UpdateCurrentState(app,x,y,z,theta(1),theta(2),theta(3));
                SendJogUART(app);
                app.HomeRunning = false;
                app.RobotState = "IDLE";
                try
                    if ~isempty(app.JogTimer) && isvalid(app.JogTimer)
                        stop(app.JogTimer);
                    end
                catch
                end
                AppendLog(app,'HOME COMPLETE');
                return;
            end

            step = app.HomeSpeed*app.JogPeriod;
            for i = 1:3
                if abs(err(i)) <= step
                    theta(i) = app.HomeTheta(i);
                else
                    theta(i) = theta(i)+sign(err(i))*step;
                end
            end
            [x,y,z] = Delta_Forward_Kinematics(theta(1),theta(2),theta(3));
            UpdateCurrentState(app,x,y,z,theta(1),theta(2),theta(3));
            SendJogUART(app);
        end

        function isOK = CheckWorkspace(app,x,y,z)
            isOK = all(isfinite([x y z])) && z >= app.Zmin && z <= app.Zmax && hypot(x,y) <= app.Rmax;
            if ~isOK
                AppendLog(app,'Workspace Limit');
            end
        end

        function isOK = CheckJointLimit(app,t1,t2,t3)
            q = [t1 t2 t3];
            isOK = all(isfinite(q)) && all(q >= app.ThetaMin) && all(q <= app.ThetaMax);
            if ~isOK
                AppendLog(app,'Joint Limit');
            end
        end

        function UpdateCurrentState(app,x,y,z,theta1,theta2,theta3)
            xyz = double([x y z]);
            theta = double([theta1 theta2 theta3]);
            if any(~isfinite(xyz)) || any(~isfinite(theta))
                error('Robot state contains NaN or Inf.');
            end

            zeroTolerance = 1e-9;
            xyz(abs(xyz) < zeroTolerance) = 0;
            theta(abs(theta) < zeroTolerance) = 0;

            app.CurrentXYZ = xyz;
            app.CurrentTheta = theta;
            app.CurrentX = xyz(1); app.CurrentY = xyz(2); app.CurrentZ = xyz(3);
            app.CurrentTheta1 = theta(1);
            app.CurrentTheta2 = theta(2);
            app.CurrentTheta3 = theta(3);
            app.TargetXYZ = xyz;
            app.TargetTheta = theta;

            % Update only the Current Position panel of the JOG tab.
            % Do not auto-overwrite the values in the FK and IK tabs.
            UpdateCurrentPositionPanel(app);
        end

        function UpdateCurrentPositionPanel(app)
            app.CurrentXEditField.Value = app.CurrentX;
            app.CurrentYEditField.Value = app.CurrentY;
            app.CurrentZEditField.Value = app.CurrentZ;
            app.CurrentTheta1EditField.Value = app.CurrentTheta1;
            app.CurrentTheta2EditField.Value = app.CurrentTheta2;
            app.CurrentTheta3EditField.Value = app.CurrentTheta3;
            drawnow limitrate nocallbacks;
        end

        function SendJogUART(app)
            if ~app.IsConnected || isempty(app.SerialObj) || ...
                    ~(app.JogRunning || app.HomeRunning)
                return;
            end

            app.JogPeriodCount = app.JogPeriodCount + 1;
            if app.JogPeriodCount < 3
                return;
            end
            app.JogPeriodCount = 0;

            theta = app.CurrentTheta;
            if numel(theta) ~= 3 || any(~isfinite(theta))
                return;
            end
            if max(abs(theta-app.LastThetaSent)) < 0.1
                return;
            end

            packet = sprintf('FK,%.2f,%.2f,%.2f',theta(1),theta(2),theta(3));
            if string(packet) == app.LastPacket
                return;
            end

            try
                writeline(app.SerialObj,packet);
                app.LastPacket = string(packet);
                app.LastThetaSent = theta;
            catch ME
                AppendLog(app,"UART ERROR : " + string(ME.message));
                StopJog(app);
            end
        end

        function JogTimerCallback(app,~,~)
            if app.EmergencyStop
                StopJog(app);
                return;
            end
            try
                if app.HomeRunning
                    UpdateHomePosition(app);
                elseif app.JogEnable && app.JogRunning
                    UpdateJogPosition(app);
                end
            catch ME
                AppendLog(app,"JOG/HOME ERROR : " + string(ME.message));
                app.HomeRunning = false;
                StopJog(app);
            end
        end

        function HandleJogButton(app,button,direction)
            direction = upper(strtrim(string(direction)));
            if ~app.JogEnable
                button.Value = false;
                TurnOffAllJogButtons(app);
                return;
            end

            if button.Value
                SetJogButtonState(app,direction);
                if app.JogRunning
                    app.JogDirection = direction;
                    app.JogPeriodCount = 0;
                    app.LastPacket = "";
                    app.LastThetaSent = [999 999 999];
                else
                    StartJog(app,direction);
                end
            else
                StopJog(app);
            end
        end

        function SetJogButtonState(app,direction)
            direction = upper(strtrim(string(direction)));
            TurnOffAllJogButtons(app);
            switch direction
                case "X+", app.XPlusButton.Value = true;
                case "X-", app.XMinusButton.Value = true;
                case "Y+", app.YPlusButton.Value = true;
                case "Y-", app.YMinusButton.Value = true;
                case "Z+", app.ZPlusButton.Value = true;
                case "Z-", app.ZMinusButton.Value = true;
                case "T1+", app.Theta1PlusButton.Value = true;
                case "T1-", app.Theta1MinusButton.Value = true;
                case "T2+", app.Theta2PlusButton.Value = true;
                case "T2-", app.Theta2MinusButton.Value = true;
                case "T3+", app.Theta3PlusButton.Value = true;
                case "T3-", app.Theta3MinusButton.Value = true;
            end
        end

        function CreateJogTimer(app)
            try
                if ~isempty(app.JogTimer)
                    for k = 1:numel(app.JogTimer)
                        if isvalid(app.JogTimer(k))
                            if string(app.JogTimer(k).Running) == "on"
                                stop(app.JogTimer(k));
                            end
                            delete(app.JogTimer(k));
                        end
                    end
                end
            catch
            end

            app.JogTimer = timer('Name','DeltaRobotJogTimer',...
                'ExecutionMode','fixedSpacing','BusyMode','drop',...
                'Period',app.JogPeriod,...
                'TimerFcn',@(src,event)JogTimerCallback(app,src,event),...
                'ErrorFcn',@(src,event)JogTimerErrorCallback(app,src,event));
        end

        function JogTimerErrorCallback(app,~,event)
            app.JogRunning = false;
            app.JogBusy = false;
            app.JogDirection = "";
            app.RobotState = "ERROR";
            TurnOffAllJogButtons(app);
            try
                errorMessage = string(event.Data.Message);
            catch
                errorMessage = "Unknown Jog Timer error";
            end
            AppendLog(app,"JOG TIMER ERROR : " + errorMessage);
        end

        function CreateTrajectoryTimer(app)
            try
                if ~isempty(app.TrajectoryTimer)
                    for k = 1:numel(app.TrajectoryTimer)
                        if isvalid(app.TrajectoryTimer(k))
                            if string(app.TrajectoryTimer(k).Running) == "on"
                                stop(app.TrajectoryTimer(k));
                            end
                            delete(app.TrajectoryTimer(k));
                        end
                    end
                end
            catch
            end

            app.TrajectoryTimer = timer('Name','DeltaRobotTrajectoryTimer',...
                'ExecutionMode','fixedRate','BusyMode','queue',...
                'Period',app.TrajectorySendPeriod,...
                'TimerFcn',@(src,event)TrajectoryTimerCallback(app,src,event),...
                'ErrorFcn',@(src,event)TrajectoryTimerErrorCallback(app,src,event));
        end

        function [t,xyz,T] = GenerateTrajectoryForRobot(app)
            H = double(app.HeightEditField.Value);
            L = double(app.LengthEditField.Value);
            trajectoryType = upper(strtrim(string(app.TrajectoryDropDown.Value)));
            dt = double(app.TrajectorySendPeriod);

            if ~isfinite(H) || H >= 0 || H < app.Zmin || H > app.Zmax
                error('Height H is invalid or out of limits.');
            end
            if ~isfinite(L) || L <= 0
                error('Size L must be greater than 0.');
            end
            if ~isfinite(dt) || dt <= 0
                dt = 0.02;
                app.TrajectorySendPeriod = dt;
            end

            speedScale = max(app.TrajectorySpeedMin,...
                min(app.TrajectorySpeedMax,app.TrajectorySpeedScale));

            switch trajectoryType
                case "CIRCLE"
                    nominalDuration = 2*pi;
                    numberOfIntervals = max(120,round(nominalDuration/dt));
                    u = linspace(0,1,numberOfIntervals+1)';
                    phase = 2*pi*QuinticBlend(app,u);
                    radius = L/2;
                    xyz = [radius*cos(phase),radius*sin(phase),...
                        H*ones(numberOfIntervals+1,1)];
                    xyz(1,:) = [L/2,0,H];
                    xyz(end,:) = xyz(1,:);

                case "TRIANGLE"
                    nominalDuration = 10/speedScale;
                    intervalsPerEdge = max(round(app.TrajectoryPolygonPointsPerEdge),...
                        round(nominalDuration/(3*dt)));
                    radius = L/sqrt(3);
                    vertices = [0,radius; L/2,-radius/2; -L/2,-radius/2; 0,radius];
                    xyz = BuildClosedPolygonByTime(app,vertices,H,intervalsPerEdge,dt);
                    xyz(1,:) = [0,L/sqrt(3),H];
                    xyz(end,:) = xyz(1,:);

                case "SQUARE"
                    nominalDuration = 12/speedScale;
                    intervalsPerEdge = max(round(app.TrajectoryPolygonPointsPerEdge),...
                        round(nominalDuration/(4*dt)));
                    a = L/2;
                    vertices = [a,a; -a,a; -a,-a; a,-a; a,a];
                    xyz = BuildClosedPolygonByTime(app,vertices,H,intervalsPerEdge,dt);
                    xyz(1,:) = [L/2,L/2,H];
                    xyz(end,:) = xyz(1,:);

                otherwise
                    error('Invalid trajectory type: %s',char(trajectoryType));
            end

            if isempty(xyz) || size(xyz,2) ~= 3 || any(~isfinite(xyz),'all')
                error('Invalid trajectory data.');
            end

            xyz(end,:) = xyz(1,:);
            t = (0:size(xyz,1)-1)'*dt;
            T = t(end);
            app.TrajectorySamplePeriod = dt;
            app.TrajectoryDuration = T;
        end

        function xyz = BuildClosedPolygonByTime(app,vertices,H,intervalsPerEdge,samplePeriod)
            vertices = double(vertices);
            intervalsPerEdge = max(2,round(intervalsPerEdge));
            if isempty(vertices) || size(vertices,2) ~= 2 || size(vertices,1) < 4
                error('Invalid polygon vertex list.');
            end
            if any(~isfinite(vertices),'all') || ~isfinite(H) || ...
                    ~isfinite(samplePeriod) || samplePeriod <= 0
                error('Invalid polygon parameters.');
            end
            if norm(vertices(end,:)-vertices(1,:)) > 1e-9
                error('Polygon is not closed.');
            end

            numberOfEdges = size(vertices,1)-1;
            sideLengths = vecnorm(diff(vertices,1,1),2,2);
            if max(abs(sideLengths-mean(sideLengths))) > max(1e-9,mean(sideLengths)*1e-8)
                error('Polygon edges are not of equal length.');
            end

            cornerHoldSamples = max(0,round(app.TrajectoryCornerHoldTime/samplePeriod));
            xyz = zeros(0,3);
            for edgeIndex = 1:numberOfEdges
                p0 = vertices(edgeIndex,:);
                p1 = vertices(edgeIndex+1,:);
                u = (0:intervalsPerEdge)'/intervalsPerEdge;
                alpha = QuinticBlend(app,u);
                segment = [p0+alpha.*(p1-p0),H*ones(intervalsPerEdge+1,1)];
                segment(1,:) = [p0,H];
                segment(end,:) = [p1,H];
                if edgeIndex > 1
                    segment = segment(2:end,:);
                end
                xyz = [xyz;segment]; %#ok<AGROW>
                if edgeIndex < numberOfEdges && cornerHoldSamples > 0
                    xyz = [xyz;repmat(xyz(end,:),cornerHoldSamples,1)]; %#ok<AGROW>
                end
            end
            xyz(end,:) = xyz(1,:);
        end

        function ClearSavedTrajectory(app)
            app.SavedTrajectoryType = "";
            app.SavedTrajectoryH = NaN;
            app.SavedTrajectoryL = NaN;
            app.SavedTrajectorySamplePeriod = NaN;
            app.SavedTrajectoryBasePeriod = NaN;
            app.SavedTrajectorySpeedScale = NaN;
            app.SavedTrajectoryXYZ = zeros(0,3);
            app.SavedTrajectoryTheta = zeros(0,3);
            app.SavedTrajectoryTime = zeros(0,1);
            app.SavedStartXYZ = zeros(0,3);
            app.SavedStartTheta = zeros(0,3);
            app.SavedApproachXYZ = zeros(0,3);
            app.SavedApproachTheta = zeros(0,3);
        end

        function same = IsSavedTrajectoryMatch(app,trajectoryType,H,L)
            trajectoryType = upper(strtrim(string(trajectoryType)));
            if trajectoryType == "CIRCLE"
                speedKey = 1.0;
            else
                speedKey = app.TrajectorySpeedScale;
            end
            same = ~isempty(app.SavedTrajectoryXYZ) && ...
                ~isempty(app.SavedTrajectoryTheta) && ...
                ~isempty(app.SavedTrajectoryTime) && ...
                app.SavedTrajectoryType == trajectoryType && ...
                isfinite(app.SavedTrajectoryH) && isfinite(app.SavedTrajectoryL) && ...
                isfinite(app.SavedTrajectorySamplePeriod) && ...
                isfinite(app.SavedTrajectoryBasePeriod) && ...
                isfinite(app.SavedTrajectorySpeedScale) && ...
                abs(app.SavedTrajectoryH-H) <= 1e-9 && ...
                abs(app.SavedTrajectoryL-L) <= 1e-9 && ...
                abs(app.SavedTrajectoryBasePeriod-app.TrajectorySendPeriod) <= 1e-12 && ...
                abs(app.SavedTrajectorySpeedScale-speedKey) <= 1e-12;
        end

        function ok = CheckTrajectoryWorkspace(app)
            ok = false;
            H = double(app.HeightEditField.Value);
            L = double(app.LengthEditField.Value);
            trajectoryType = upper(strtrim(string(app.TrajectoryDropDown.Value)));

            if ~isfinite(H) || H >= 0 || H < app.Zmin || H > app.Zmax
                AppendLog(app,'TRAJECTORY ERROR : Invalid H.');
                return;
            end
            if ~isfinite(L) || L <= 0
                AppendLog(app,'TRAJECTORY ERROR : L must be greater than 0.');
                return;
            end

            if IsSavedTrajectoryMatch(app,trajectoryType,H,L)
                app.TrajectoryType = app.SavedTrajectoryType;
                app.TrajectoryHeight = app.SavedTrajectoryH;
                app.TrajectoryLength = app.SavedTrajectoryL;
                app.TrajectoryXYZ = app.SavedTrajectoryXYZ;
                app.TrajectoryTheta = app.SavedTrajectoryTheta;
                app.TrajectoryTime = app.SavedTrajectoryTime;
                app.TrajectorySamplePeriod = app.SavedTrajectorySamplePeriod;
                app.TrajectoryDuration = app.TrajectoryTime(end);
                app.TrajectoryReady = true;
                PlotTrajectory(app,app.TrajectoryXYZ(:,1),app.TrajectoryXYZ(:,2),app.TrajectoryXYZ(:,3));
                PlotTheta(app,app.TrajectoryTime,app.TrajectoryTheta(:,1),...
                    app.TrajectoryTheta(:,2),app.TrajectoryTheta(:,3));
                AppendLog(app,sprintf('REUSE TRAJECTORY : %s, H=%.3f, L=%.3f, T=%.3f s.',...
                    char(trajectoryType),H,L,app.TrajectoryDuration));
                ok = true;
                return;
            end

            try
                [t,xyz,T] = GenerateTrajectoryForRobot(app);
            catch ME
                AppendLog(app,"TRAJECTORY GENERATION ERROR : " + string(ME.message));
                return;
            end

            [theta,ikOK,errorMessage] = CalculateTrajectoryIK(app,xyz);
            if ~ikOK
                AppendLog(app,"TRAJECTORY IK ERROR : " + errorMessage);
                return;
            end

            xyz(end,:) = xyz(1,:);
            theta(end,:) = theta(1,:);
            startXYZ = xyz(1,:);
            startTheta = theta(1,:);
            approachXYZ = [startXYZ(1),startXYZ(2),startXYZ(3)+app.TrajectoryApproachClearance];
            [approachTheta,approachOK,approachError] = CalculateTrajectoryIK(app,approachXYZ);
            if ~approachOK
                AppendLog(app,"APPROACH ERROR : " + approachError);
                return;
            end

            if trajectoryType == "CIRCLE"
                speedKey = 1.0;
            else
                speedKey = app.TrajectorySpeedScale;
            end

            app.SavedTrajectoryType = trajectoryType;
            app.SavedTrajectoryH = H;
            app.SavedTrajectoryL = L;
            app.SavedTrajectorySamplePeriod = app.TrajectorySendPeriod;
            app.SavedTrajectoryBasePeriod = app.TrajectorySendPeriod;
            app.SavedTrajectorySpeedScale = speedKey;
            app.SavedTrajectoryXYZ = xyz;
            app.SavedTrajectoryTheta = theta;
            app.SavedTrajectoryTime = t;
            app.SavedStartXYZ = startXYZ;
            app.SavedStartTheta = startTheta;
            app.SavedApproachXYZ = approachXYZ;
            app.SavedApproachTheta = approachTheta(1,:);

            app.TrajectoryType = trajectoryType;
            app.TrajectoryHeight = H;
            app.TrajectoryLength = L;
            app.TrajectoryXYZ = xyz;
            app.TrajectoryTheta = theta;
            app.TrajectoryTime = t;
            app.TrajectoryDuration = T;
            app.TrajectoryReady = true;

            PlotTrajectory(app,xyz(:,1),xyz(:,2),xyz(:,3));
            PlotTheta(app,t,theta(:,1),theta(:,2),theta(:,3));

            closureXYZ = norm(xyz(end,:)-xyz(1,:));
            closureTheta = max(abs(theta(end,:)-theta(1,:)));
            AppendLog(app,sprintf(['NEW TRAJECTORY : %s, H=%.3f, L=%.3f, Speed=%.2fx, ' ...
                'points=%d, T=%.3f s, closure=%.12f mm / %.12f deg.'],...
                char(trajectoryType),H,L,speedKey,size(theta,1),T,closureXYZ,closureTheta));
            AppendLog(app,sprintf('START=[%.3f %.3f %.3f], APPROACH=[%.3f %.3f %.3f].',...
                startXYZ(1),startXYZ(2),startXYZ(3),...
                approachXYZ(1),approachXYZ(2),approachXYZ(3)));
            ok = true;
        end

        function [thetaSegment,xyzSegment] = BuildCartesianSegmentByTime(app,p0,p1,duration)
            p0 = reshape(double(p0),1,[]);
            p1 = reshape(double(p1),1,[]);
            if numel(p0) ~= 3 || numel(p1) ~= 3 || ...
                    any(~isfinite(p0)) || any(~isfinite(p1))
                error('Invalid start or end point of Cartesian segment.');
            end

            dt = app.TrajectorySendPeriod;
            if ~isfinite(duration) || duration <= 0
                duration = dt;
            end
            numberOfIntervals = max(2,round(duration/dt));
            u = linspace(0,1,numberOfIntervals+1)';
            s = QuinticBlend(app,u);
            xyzSegment = p0+s.*(p1-p0);
            xyzSegment(1,:) = p0;
            xyzSegment(end,:) = p1;
            [thetaSegment,ok,errorMessage] = CalculateTrajectoryIK(app,xyzSegment);
            if ~ok
                error('Invalid Cartesian segment: %s',char(errorMessage));
            end
        end

        function holdSegment = BuildHoldSegmentByTime(app,theta,duration)
            theta = reshape(double(theta),1,[]);
            if numel(theta) ~= 3 || any(~isfinite(theta))
                error('Invalid hold-position angles.');
            end
            numberOfSamples = max(1,round(max(duration,0)/app.TrajectorySendPeriod));
            holdSegment = repmat(theta,numberOfSamples,1);
        end

        function SetTrajectorySpeedScale(app,newSpeedScale)
            if app.TrajectoryRunning
                AppendLog(app,'SPEED BLOCKED : Trajectory is running.');
                return;
            end
            newSpeedScale = double(newSpeedScale);
            if ~isfinite(newSpeedScale)
                return;
            end
            newSpeedScale = max(app.TrajectorySpeedMin,min(app.TrajectorySpeedMax,newSpeedScale));
            newSpeedScale = round(newSpeedScale*100)/100;
            if abs(newSpeedScale-app.TrajectorySpeedScale) <= 1e-12
                return;
            end

            app.TrajectorySpeedScale = newSpeedScale;
            app.TrajectorySpeedLabel.Text = sprintf('%.2fx',newSpeedScale);
            ClearSavedTrajectory(app);
            app.TrajectoryReady = false;
            if upper(string(app.TrajectoryDropDown.Value)) == "CIRCLE"
                AppendLog(app,sprintf('POLYGON SPEED = %.2fx (not applied to Circle).',newSpeedScale));
            else
                AppendLog(app,sprintf('TRAJECTORY SPEED = %.2fx.',newSpeedScale));
            end
        end

        function IncreaseTrajectorySpeed(app)
            SetTrajectorySpeedScale(app,app.TrajectorySpeedScale+app.TrajectorySpeedStep);
        end

        function DecreaseTrajectorySpeed(app)
            SetTrajectorySpeedScale(app,app.TrajectorySpeedScale-app.TrajectorySpeedStep);
        end

        function HandleTrajectorySend(app)
            AppendLog(app,'Checking trajectory and inverse kinematics...');
            drawnow;
            if ~CheckTrajectoryWorkspace(app)
                uialert(app.DeltaRobotSimulationUIFigure,...
                    ['Invalid trajectory.' newline 'Check H, L and feedback.'],...
                    'Trajectory Error','Icon','error');
                return;
            end
            AppendLog(app,sprintf('Trajectory ready : %d points, dt=%.3f s, T=%.3f s.',...
                size(app.TrajectoryTheta,1),app.TrajectorySendPeriod,app.TrajectoryDuration));
            RequestHomeBeforeTrajectory(app);
        end

        function RequestHomeBeforeTrajectory(app)
            if ~app.IsConnected || isempty(app.SerialObj)
                uialert(app.DeltaRobotSimulationUIFigure,'UART is not connected.',...
                    'UART Error','Icon','warning');
                return;
            end
            if app.TrajectoryRunning
                AppendLog(app,'SEND BLOCKED : Trajectory is running.');
                return;
            end
            if ~app.TrajectoryReady || isempty(app.SavedTrajectoryTheta)
                AppendLog(app,'HOME ERROR : Saved trajectory is empty.');
                return;
            end

            if app.JogRunning || app.HomeRunning
                app.HomeRunning = false;
                StopJog(app);
            end
            ResetTrajectoryExecutionState(app);

            try
                writeline(app.SerialObj,'HOME');
                app.LastPacket = "HOME";
                app.PacketTextArea.Value = {'HOME'};
                AppendLog(app,'TX : HOME');
                AppendLog(app,'HOME sent; App starts immediately without waiting for HOMEOK/POS.');
            catch ME
                AppendLog(app,"HOME UART ERROR : " + string(ME.message));
                return;
            end

            UpdateCurrentState(app,app.HomeXYZ(1),app.HomeXYZ(2),app.HomeXYZ(3),...
                app.HomeTheta(1),app.HomeTheta(2),app.HomeTheta(3));
            StartTrajectoryRobot(app);
        end

        function StartTrajectoryRobot(app)
            if ~app.IsConnected || isempty(app.SerialObj) || ...
                    ~app.TrajectoryReady || isempty(app.SavedTrajectoryTheta)
                AppendLog(app,'START ERROR : UART or trajectory data not ready.');
                return;
            end

            expectedApproach = [app.SavedStartXYZ(1),app.SavedStartXYZ(2),...
                app.SavedStartXYZ(3)+app.TrajectoryApproachClearance];
            if norm(app.SavedApproachXYZ-expectedApproach) > 1e-9
                error('Approach point is not vertically above Start.');
            end

            if isempty(app.TrajectoryTimer) || ~isvalid(app.TrajectoryTimer)
                CreateTrajectoryTimer(app);
            end
            if string(app.TrajectoryTimer.Running) == "on"
                stop(app.TrajectoryTimer);
            end
            app.TrajectoryTimer.Period = app.TrajectorySendPeriod;
            ResetTrajectoryExecutionState(app);

            homeHold = BuildHoldSegmentByTime(app,app.HomeTheta,app.TrajectoryHomeHoldTime);
            [approachMove,approachXYZ] = BuildCartesianSegmentByTime(app,app.HomeXYZ,...
                app.SavedApproachXYZ,app.TrajectoryApproachMoveTime);
            approachMove = approachMove(2:end,:);
            approachXYZ = approachXYZ(2:end,:);
            approachHold = BuildHoldSegmentByTime(app,app.SavedApproachTheta,...
                app.TrajectoryApproachHoldTime);
            [descentMove,descentXYZ] = BuildCartesianSegmentByTime(app,...
                app.SavedApproachXYZ,app.SavedStartXYZ,app.TrajectoryDescentTime);
            descentMove = descentMove(2:end,:);
            descentXYZ = descentXYZ(2:end,:);

            if max(abs(descentXYZ(:,1)-app.SavedStartXYZ(1))) > 1e-9 || ...
                    max(abs(descentXYZ(:,2)-app.SavedStartXYZ(2))) > 1e-9
                error('Approach -> Start segment is not vertical.');
            end

            startHold = BuildHoldSegmentByTime(app,app.SavedStartTheta,...
                app.TrajectoryStartHoldTime);
            drawSegment = app.SavedTrajectoryTheta;
            drawSegment(1,:) = app.SavedStartTheta;
            drawSegment(end,:) = app.SavedStartTheta;
            drawSegment = drawSegment(2:end,:);
            endHold = BuildHoldSegmentByTime(app,app.SavedStartTheta,...
                app.TrajectoryEndHoldTime);

            trajectoryStream = [homeHold;approachMove;approachHold;descentMove;...
                startHold;drawSegment;endHold];
            phaseVector = [repmat("HOME_HOLD",size(homeHold,1),1);...
                repmat("APPROACH_MOVE",size(approachMove,1),1);...
                repmat("APPROACH_HOLD",size(approachHold,1),1);...
                repmat("DESCEND_Z",size(descentMove,1),1);...
                repmat("START_HOLD",size(startHold,1),1);...
                repmat("DRAW",size(drawSegment,1),1);...
                repmat("END_HOLD",size(endHold,1),1)];

            if isempty(trajectoryStream) || size(trajectoryStream,2) ~= 3 || ...
                    any(~isfinite(trajectoryStream),'all') || ...
                    size(trajectoryStream,1) ~= numel(phaseVector)
                error('Invalid trajectory execution stream.');
            end

            app.TrajectoryStreamTheta = trajectoryStream;
            app.TrajectoryStreamPhase = phaseVector;
            app.TrajectoryStreamTime = (0:size(trajectoryStream,1)-1)'*app.TrajectorySendPeriod;
            app.TrajectoryIndex = 1;
            app.TrajectoryPhase = phaseVector(1);
            app.PreviousTrajectoryPhase = "";
            app.TrajectoryRunning = true;
            app.TrajectoryBusy = false;
            app.RobotState = "TRAJECTORY";
            app.LastPacket = "";
            app.LastThetaSent = [999 999 999];
            app.ActualFeedbackReceived = false;
            app.ActualTrajectoryXYZ = zeros(0,3);
            try
                if ~isempty(app.ActualTrajectoryLine) && isgraphics(app.ActualTrajectoryLine)
                    clearpoints(app.ActualTrajectoryLine);
                end
            catch
            end

            app.SendButton.Enable = 'off';
            app.SendButton.Text = 'RUNNING...';
            app.TrajectorySpeedDownButton.Enable = 'off';
            app.TrajectorySpeedUpButton.Enable = 'off';

            AppendLog(app,sprintf('HOME XYZ=[%.3f %.3f %.3f].',app.HomeXYZ));
            AppendLog(app,sprintf('APPROACH XYZ=[%.3f %.3f %.3f].',app.SavedApproachXYZ));
            AppendLog(app,sprintf('START XYZ=[%.3f %.3f %.3f].',app.SavedStartXYZ));
            AppendLog(app,sprintf('APPROACH_MOVE=%d packets; DESCEND_Z=%d packets.',...
                size(approachMove,1),size(descentMove,1)));

            start(app.TrajectoryTimer);
            AppendLog(app,sprintf('STREAM START : %d packets, dt=%.3f s, total=%.3f s.',...
                size(trajectoryStream,1),app.TrajectorySendPeriod,app.TrajectoryStreamTime(end)));
        end

        function TrajectoryTimerCallback(app,~,~)
            if ~app.TrajectoryRunning || app.TrajectoryBusy
                return;
            end
            app.TrajectoryBusy = true;
            cleanupObject = onCleanup(@()ReleaseTrajectoryBusy(app)); %#ok<NASGU>

            if ~app.IsConnected || isempty(app.SerialObj)
                AppendLog(app,'TRAJECTORY ERROR : UART disconnected.');
                FinishTrajectoryExecution(app,false);
                return;
            end

            numberOfPackets = size(app.TrajectoryStreamTheta,1);
            index = app.TrajectoryIndex;
            if numberOfPackets < 1 || index > numberOfPackets
                FinishTrajectoryExecution(app,index > numberOfPackets);
                return;
            end

            theta = app.TrajectoryStreamTheta(index,:);
            if any(~isfinite(theta))
                AppendLog(app,'TRAJECTORY ERROR : Invalid theta packet.');
                FinishTrajectoryExecution(app,false);
                return;
            end

            currentPhase = app.TrajectoryStreamPhase(index);
            if currentPhase ~= app.PreviousTrajectoryPhase
                app.TrajectoryPhase = currentPhase;
                app.PreviousTrajectoryPhase = currentPhase;
                AppendLog(app,"PHASE : " + currentPhase);
            end

            packet = sprintf('FK,%.4f,%.4f,%.4f',theta(1),theta(2),theta(3));
            try
                writeline(app.SerialObj,packet);
            catch ME
                AppendLog(app,"TRAJECTORY UART ERROR : " + string(ME.message));
                FinishTrajectoryExecution(app,false);
                return;
            end

            app.LastPacket = string(packet);
            app.LastThetaSent = theta;
            app.CommandTheta = theta;

            try
                [x,y,z] = Delta_Forward_Kinematics(theta(1),theta(2),theta(3));
                app.CommandXYZ = [x y z];
                updateStride = max(1,round(app.TrajectoryGUIUpdateStride));
                if index == 1 || mod(index,updateStride) == 0 || index == numberOfPackets
                    UpdateCurrentState(app,x,y,z,theta(1),theta(2),theta(3));
                    app.PacketTextArea.Value = {packet};
                    drawnow limitrate nocallbacks;
                end
            catch ME
                AppendLog(app,"TRAJECTORY FK ERROR : " + string(ME.message));
            end

            logStride = max(1,round(app.TrajectoryLogStride));
            if index == 1 || mod(index,logStride) == 0 || index == numberOfPackets
                AppendLog(app,sprintf('TX [%d/%d] : %.3f %.3f %.3f',...
                    index,numberOfPackets,theta(1),theta(2),theta(3)));
            end

            app.TrajectoryIndex = index+1;
            if app.TrajectoryIndex > numberOfPackets
                FinishTrajectoryExecution(app,true);
            end
        end

        function ReleaseTrajectoryBusy(app)
            app.TrajectoryBusy = false;
        end

        function FinishTrajectoryExecution(app,completedNormally)
            if nargin < 2
                completedNormally = true;
            end
            try
                if ~isempty(app.TrajectoryTimer) && isvalid(app.TrajectoryTimer) && ...
                        string(app.TrajectoryTimer.Running) == "on"
                    stop(app.TrajectoryTimer);
                end
            catch
            end

            if completedNormally && app.IsConnected && ~isempty(app.SerialObj) && ...
                    ~isempty(app.SavedStartTheta)
                finalTheta = app.SavedStartTheta;
                finalPacket = sprintf('FK,%.4f,%.4f,%.4f',finalTheta(1),finalTheta(2),finalTheta(3));
                try
                    writeline(app.SerialObj,finalPacket);
                    app.LastPacket = string(finalPacket);
                    app.LastThetaSent = finalTheta;
                catch ME
                    AppendLog(app,"FINAL PACKET ERROR : " + string(ME.message));
                end
                UpdateCurrentState(app,app.SavedStartXYZ(1),app.SavedStartXYZ(2),...
                    app.SavedStartXYZ(3),finalTheta(1),finalTheta(2),finalTheta(3));
            end

            app.TrajectoryRunning = false;
            app.TrajectoryBusy = false;
            app.TrajectoryIndex = 1;
            app.TrajectoryPhase = "IDLE";
            app.PreviousTrajectoryPhase = "";
            app.TrajectoryStreamTheta = zeros(0,3);
            app.TrajectoryStreamTime = zeros(0,1);
            app.TrajectoryStreamPhase = strings(0,1);
            app.RobotState = "IDLE";
            app.SendButton.Enable = 'on';
            app.SendButton.Text = 'SEND';
            app.TrajectorySpeedDownButton.Enable = 'on';
            app.TrajectorySpeedUpButton.Enable = 'on';

            if completedNormally
                AppendLog(app,'TRAJECTORY COMPLETED : Robot stopped at the saved Start point.');
            else
                AppendLog(app,'TRAJECTORY STOPPED BY ERROR.');
            end
        end

        function StopTrajectoryRobot(app,sendStop)
            if nargin < 2
                sendStop = true;
            end
            try
                if ~isempty(app.TrajectoryTimer) && isvalid(app.TrajectoryTimer) && ...
                        string(app.TrajectoryTimer.Running) == "on"
                    stop(app.TrajectoryTimer);
                end
            catch
            end

            if sendStop && app.IsConnected && ~isempty(app.SerialObj)
                try
                    writeline(app.SerialObj,'STOP');
                    app.LastPacket = "STOP";
                    AppendLog(app,'TX : STOP');
                catch ME
                    AppendLog(app,"STOP UART ERROR : " + string(ME.message));
                end
            end

            ResetTrajectoryExecutionState(app);
            app.RobotState = "IDLE";
            try
                app.SendButton.Enable = 'on';
                app.SendButton.Text = 'SEND';
                app.TrajectorySpeedDownButton.Enable = 'on';
                app.TrajectorySpeedUpButton.Enable = 'on';
            catch
            end
        end

        function TrajectoryTimerErrorCallback(app,~,event)
            try
                errorMessage = string(event.Data.Message);
            catch
                errorMessage = "Unknown timer error";
            end
            AppendLog(app,"TRAJECTORY TIMER ERROR : " + errorMessage);
            FinishTrajectoryExecution(app,false);
        end

    end


    methods (Access = private)

        % Code that executes after component creation
        % Code that executes after component creation
        function startupFcn(app)

            CreateTrajectorySpeedControls(app);

            try
                InitializeGUI(app);
            catch ME
                warning('DeltaRobotGUI:InitializeGUIError',...
                    'InitializeGUI error: %s',ME.message);
            end

            app.IsInitialized = false;
            app.IsSimulationFinished = false;
            app.SerialObj = [];
            app.IsConnected = false;
            app.LastPacket = "";
            app.LastThetaSent = [999 999 999];
            app.RobotState = "IDLE";
            app.EmergencyStop = false;

            app.ThetaMin = -50;
            app.ThetaMax = 30;
            app.Zmin = -430;
            app.Zmax = -170;
            app.Rmax = 200;

            app.HomeTheta = [0 0 0];
            app.HomeRunning = false;
            app.HomeSpeed = 20;
            app.HomeTolerance = 0.20;

            try
                [homeX,homeY,homeZ] = Delta_Forward_Kinematics(...
                    app.HomeTheta(1),app.HomeTheta(2),app.HomeTheta(3));
                app.HomeXYZ = [homeX homeY homeZ];
            catch ME
                app.HomeXYZ = [0 0 0];
                AppendLog(app,"HOME FK ERROR : " + string(ME.message));
            end

            app.CurrentXYZ = app.HomeXYZ;
            app.CurrentTheta = app.HomeTheta;
            app.CurrentX = app.HomeXYZ(1);
            app.CurrentY = app.HomeXYZ(2);
            app.CurrentZ = app.HomeXYZ(3);
            app.CurrentTheta1 = app.HomeTheta(1);
            app.CurrentTheta2 = app.HomeTheta(2);
            app.CurrentTheta3 = app.HomeTheta(3);
            app.TargetXYZ = app.HomeXYZ;
            app.TargetTheta = app.HomeTheta;
            app.CommandXYZ = app.HomeXYZ;
            app.CommandTheta = app.HomeTheta;
            UpdateCurrentPositionPanel(app);

            try
                app.ModeButtonGroup.SelectedObject = app.FKButton;
            catch
            end

            app.JogEnable = false;
            app.JogRunning = false;
            app.JogBusy = false;
            app.JogMode = "XYZ";
            app.JogDirection = "";
            app.JogAxis = "";
            app.JogLinearSpeed = 20;
            app.JogJointSpeed = 20;
            app.JogPeriod = 0.02;
            app.JogPeriodCount = 0;
            try
                app.JogStepEditField.Value = app.JogLinearSpeed;
                app.JogSwitch.Value = 'Off';
                app.JogModeSwitch.Value = 'XYZ';
                TurnOffAllJogButtons(app);
            catch
            end

            app.TrajectorySendPeriod = 0.02;
            app.TrajectorySamplePeriod = app.TrajectorySendPeriod;
            app.TrajectoryApproachMoveTime = 3.0;
            app.TrajectoryDescentTime = 1.5;
            app.TrajectoryApproachClearance = 10.0;
            app.TrajectoryHomeHoldTime = 0.30;
            app.TrajectoryApproachHoldTime = 0.20;
            app.TrajectoryStartHoldTime = 0.50;
            app.TrajectoryEndHoldTime = 2.00;
            app.TrajectoryCornerHoldTime = 0.0;

            app.TrajectorySpeedScale = 1.0;
            app.TrajectorySpeedMin = 0.50;
            app.TrajectorySpeedMax = 2.00;
            app.TrajectorySpeedStep = 0.25;
            app.TrajectoryPolygonPointsPerEdge = 30;
            app.TrajectorySpeedLabel.Text = '1.00x';

            app.TrajectoryEndpointThetaTolerance = 0.25;
            app.TrajectoryEndpointXYZTolerance = 0.75;
            ClearSavedTrajectory(app);
            ResetTrajectoryExecutionState(app);

            app.TrajectoryReady = false;
            app.TrajectoryType = "";
            app.TrajectoryHeight = 0;
            app.TrajectoryLength = 0;
            app.TrajectoryXYZ = zeros(0,3);
            app.TrajectoryTheta = zeros(0,3);
            app.TrajectoryTime = zeros(0,1);
            app.TrajectoryDuration = 0;

            app.ActualFeedbackReceived = false;
            app.ActualTrajectoryXYZ = zeros(0,3);
            app.CommandTrajectoryLine = [];
            app.ActualTrajectoryLine = [];
            app.TrajectoryFeedbackCounter = 0;
            app.TrajectoryGUIUpdateStride = 5;
            app.TrajectoryLogStride = 50;

            try
                app.StatusLabel.Text = "Status : Disconnected";
                app.StatusLabel.FontColor = [1 0 0];
                app.CONNECTButton.Enable = 'on';
                app.DISCONNECTButton.Enable = 'off';
                app.SendButton.Enable = 'on';
                app.SendButton.Text = 'SEND';
            catch
            end

            try
                baudItems = string(app.BaudDropDown.Items);
                if any(baudItems == "115200")
                    app.BaudDropDown.Value = '115200';
                end
                ports = serialportlist("available");
                if isempty(ports)
                    ports = serialportlist("all");
                end
                if ~isempty(ports)
                    app.COMDropDown.Items = cellstr(ports);
                    app.COMDropDown.Value = char(ports(1));
                end
            catch ME
                AppendLog(app,"COM SCAN WARNING : " + string(ME.message));
            end

            try
                CreateJogTimer(app);
            catch ME
                AppendLog(app,"CREATE JOG TIMER ERROR : " + string(ME.message));
            end
            try
                CreateTrajectoryTimer(app);
            catch ME
                AppendLog(app,"CREATE TRAJECTORY TIMER ERROR : " + string(ME.message));
            end

            AppendLog(app,"========================================");
            AppendLog(app,"DELTA ROBOT GUI STARTED");
            AppendLog(app,sprintf('HOME XYZ : [%.3f %.3f %.3f] mm',app.HomeXYZ));
            AppendLog(app,sprintf('TRAJECTORY PERIOD : %.3f s',app.TrajectorySendPeriod));
            AppendLog(app,'DRAW MODE : TIME-BASED, QUINTIC BLEND');
            AppendLog(app,'Circle T=2*pi; Triangle T=10/scale; Square T=12/scale');
            AppendLog(app,'HOME -> diagonal Approach -> vertical Start -> Draw -> Start');
            AppendLog(app,'FK/IK tabs are not auto-updated by HOME, JOG or trajectory.');
            AppendLog(app,"========================================");
        end

        function CALCULATEFKButtonPushed(app, event)
    % Read input values
    theta1 = app.numTheta1.Value;
    theta2 = app.numTheta2.Value;
    theta3 = app.numTheta3.Value;

    try

        % Call forward kinematics
        [x,y,z] = Delta_Forward_Kinematics(theta1,theta2,theta3);

    catch ME

        uialert(app.DeltaRobotSimulationUIFigure,...
            ME.message,...
            'Forward Kinematics Error');

        return

    end

    % Remove numerical round-off
    tol = 1e-10;

    if abs(x)<tol
    x=0;
    end

    if abs(y)<tol
    y=0;
    end

    if abs(z)<tol
    z=0;
    end

  %% Modified 12/7
app.numX.Value = x;
app.numY.Value = y;
app.numZ.Value = z;
        end

        % Button pushed function: CALCULATEIKButton
        function CALCULATEIKButtonPushed(app, event)
  % Button pushed function: CALCULATEIKButton

    % Read input coordinates
    x = app.numXin.Value;
    y = app.numYin.Value;
    z = app.numZin.Value;

    % QUICK WORKSPACE CHECK

    % Use the shared limits declared in properties.
    % Do not modify app.Rmax inside the callback.
    if sqrt(x^2+y^2) > app.Rmax

        uialert(app.DeltaRobotSimulationUIFigure,...
            'Target point is outside the robot working radius.',...
            'Workspace Error',...
            'Icon','error');

        return;

    end

    % The delta robot works only below its base
    if z >= 0

        uialert(app.DeltaRobotSimulationUIFigure,...
            'Z must be less than 0.',...
            'Workspace Error',...
            'Icon','error');

        return;

    end

    % COMPUTE INVERSE KINEMATICS

    try

        [theta1,theta2,theta3] = ...
            Delta_Inverse_Kinematics(x,y,z);

    catch ME

        uialert(app.DeltaRobotSimulationUIFigure,...
            ME.message,...
            'Inverse Kinematics Error',...
            'Icon','error');

        return;

    end

    % CHECK IK RESULT

    if any(isnan([theta1 theta2 theta3]))

        uialert(app.DeltaRobotSimulationUIFigure,...
            ['Target point is outside the robot workspace.' newline ...
             'No inverse kinematics solution exists.'],...
            'Workspace Error',...
            'Icon','error');

        return;

    end

    % CHECK JOINT ANGLE LIMITS
   
    if any([theta1 theta2 theta3] < app.ThetaMin) || ...
       any([theta1 theta2 theta3] > app.ThetaMax)

        uialert(app.DeltaRobotSimulationUIFigure,...
            'Target point requires joint angles beyond the allowed limits.',...
            'Joint Limit',...
            'Icon','warning');

        return;

    end

%% Modified 12/7
app.numTheta1_out.Value = round(theta1,2);
app.numTheta2_out.Value = round(theta2,2);
app.numTheta3_out.Value = round(theta3,2);
        end

        % Button pushed function: StartButton
        % Button pushed function: StartButton
        function StartButtonPushed(app, event) %#ok<INUSD>
            try
                if ~bdIsLoaded(app.ModelName)
                    load_system(app.ModelName);
                end
            catch ME
                uialert(app.DeltaRobotSimulationUIFigure,ME.message,...
                    'Cannot load Simulink model','Icon','error');
                return;
            end

            app.IsInitialized = true;
            app.IsSimulationFinished = false;
            app.HeightEditField.Enable = 'on';
            app.LengthEditField.Enable = 'on';
            app.TrajectoryDropDown.Enable = 'on';
            app.TrajectorySpeedDownButton.Enable = 'on';
            app.TrajectorySpeedUpButton.Enable = 'on';
            app.RunButton.Enable = 'on';
            app.StopButton.Enable = 'on';
            app.ResetButton.Enable = 'on';
            app.StartButton.Enable = 'off';
            app.RunButton.Text = 'RUN SIMULATION';

            uialert(app.DeltaRobotSimulationUIFigure,...
                'Simulation initialized successfully.','Notice','Icon','success');
        end

        function StopButtonPushed(app, event)
% Stop the simulation if it is running

if bdIsLoaded(app.ModelName)

    try
        set_param(app.ModelName,...
            'SimulationCommand','stop');
    catch
    end

end

% Keep the initialized state

app.IsSimulationFinished = false;

% Do NOT reset IsInitialized

% Update GUI

app.RunButton.Enable = 'on';
app.RunButton.Text = 'RUN SIMULATION';

app.StopButton.Enable = 'on';
app.ResetButton.Enable = 'on';

app.StartButton.Enable = 'off';

uialert(app.DeltaRobotSimulationUIFigure,...
    'Simulation stopped.',...
    'Notice',...
    'Icon','success');
        end

        % Button pushed function: ResetButton
        % Button pushed function: ResetButton
        function ResetButtonPushed(app, event) %#ok<INUSD>
            try
                if bdIsLoaded(app.ModelName)
                    set_param(app.ModelName,'SimulationCommand','stop');
                end
            catch
            end

            StopTrajectoryRobot(app,false);
            app.HomeRunning = false;
            StopJog(app);
            ClearSavedTrajectory(app);
            ResetTrajectoryExecutionState(app);

            app.HeightEditField.Value = 0;
            app.LengthEditField.Value = 0;
            app.TrajectoryDropDown.Value = 'Circle';
            app.TrajectorySpeedScale = 1.0;
            app.TrajectorySpeedLabel.Text = '1.00x';

            app.TrajectoryReady = false;
            app.TrajectoryType = "";
            app.TrajectoryHeight = 0;
            app.TrajectoryLength = 0;
            app.TrajectoryXYZ = zeros(0,3);
            app.TrajectoryTheta = zeros(0,3);
            app.TrajectoryTime = zeros(0,1);
            app.TrajectoryDuration = 0;
            app.ActualTrajectoryXYZ = zeros(0,3);
            app.CommandTrajectoryLine = [];
            app.ActualTrajectoryLine = [];
            app.IsSimulationFinished = false;

            UpdateCurrentState(app,app.HomeXYZ(1),app.HomeXYZ(2),app.HomeXYZ(3),...
                app.HomeTheta(1),app.HomeTheta(2),app.HomeTheta(3));

            cla(app.ThetaAxes,'reset');
            cla(app.TrajectoryAxes,'reset');
            app.RunButton.Enable = 'on';
            app.RunButton.Text = 'RUN SIMULATION';
            app.StopButton.Enable = 'on';
            app.ResetButton.Enable = 'on';
            app.StartButton.Enable = 'off';
            app.TrajectorySpeedDownButton.Enable = 'on';
            app.TrajectorySpeedUpButton.Enable = 'on';

            uialert(app.DeltaRobotSimulationUIFigure,...
                'Parameters and trajectory data have been reset.',...
                'Notice','Icon','success');
        end

        function RunButtonPushed(app, event)
% Button pushed function: RunButton

cleanup = onCleanup(@() set(app.RunButton,'Enable','on'));

app.RunButton.Enable = 'off';
app.RunButton.Text   = "RUNNING...";
drawnow;

%%==========================================================
%% CHECK START
%%==========================================================

if ~app.IsInitialized

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Please press START first.',...
        'Notice',...
        'Icon','warning');

    return;

end

%%==========================================================
%% READ PARAMETERS
%%==========================================================

H = app.HeightEditField.Value;
L = app.LengthEditField.Value;

%%==========================================================
%% VALIDATE INPUT
%%==========================================================

if H >= 0

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Height H must be less than 0.',...
        'Workspace Error',...
        'Icon','error');

    return;

end

if L <= 0

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Trajectory size must be greater than 0.',...
        'Workspace Error',...
        'Icon','error');

    return;

end

%%==========================================================
%% CHECK WORKSPACE
%%==========================================================

if ~CheckTrajectoryWorkspace(app)

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Trajectory exceeds the workspace.',...
        'Workspace Error',...
        'Icon','error');

    return;

end

%%==========================================================
%% SELECT TRAJECTORY
%%==========================================================

switch app.TrajectoryDropDown.Value

    case 'Circle'
        mode = 1;

    case 'Triangle'
        mode = 2;

    case 'Square'
        mode = 3;

    otherwise
        mode = 1;

end

%%==========================================================
%% LOAD MODEL
%%==========================================================

mdl = char(app.ModelName);

if ~bdIsLoaded(mdl)
    load_system(mdl);
end

%%==========================================================
%% UPDATE SIMULINK PARAMETERS
%%==========================================================

try

    set_param([mdl '/Trajectory_Mode'],'Value',num2str(mode));

    set_param([mdl '/Circle_Height'],'Value',num2str(H));
    set_param([mdl '/Triangle_Height'],'Value',num2str(H));
    set_param([mdl '/Square_Height'],'Value',num2str(H));

    set_param([mdl '/Circle_Size'],'Value',num2str(L));
    set_param([mdl '/Triangle_Size'],'Value',num2str(L));
    set_param([mdl '/Square_Size'],'Value',num2str(L));

catch ME

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        ME.message,...
        'Set Parameter Error',...
        'Icon','error');

    return;

end

AppendLog(app,"Simulation Started");

%%==========================================================
%% RUN SIMULATION
%%==========================================================

try

    simIn = Simulink.SimulationInput(mdl);

    out = sim(simIn);

catch ME

    app.RunButton.Text = "RUN SIMULATION";

    uialert(app.DeltaRobotSimulationUIFigure,...
        ME.message,...
        'Simulation Error',...
        'Icon','error');

    return;

end

%%==========================================================
%% READ JOINT ANGLES
%%==========================================================

theta1 = out.theta1_sim;
theta2 = out.theta2_sim;
theta3 = out.theta3_sim;

t   = theta1.time;

th1 = theta1.signals.values;
th2 = theta2.signals.values;
th3 = theta3.signals.values;

PlotTheta(app,t,th1,th2,th3);

%%==========================================================
%% READ TRAJECTORY
%%==========================================================

traj = out.simout3;

xyz = traj.signals.values;

PlotTrajectory(app,...
    xyz(:,1),...
    xyz(:,2),...
    xyz(:,3));

%%==========================================================
%% STORE TRAJECTORY DATA
%%==========================================================

app.TrajectoryReady = true;

app.TrajectoryType = app.TrajectoryDropDown.Value;

app.TrajectoryHeight = H;

app.TrajectoryLength = L;

app.TrajectoryXYZ = xyz;

app.TrajectoryTheta = [th1 th2 th3];

app.TrajectoryTime = t;

%%==========================================================
%% STATE
%%==========================================================

app.IsSimulationFinished = true;

app.RobotState = "IDLE";

app.RunButton.Text = "RUN SIMULATION";

AppendLog(app,"Simulation Finished");

uialert(app.DeltaRobotSimulationUIFigure,...
    'Simulation completed.',...
    'Success',...
    'Icon','success');
        end

        % Button pushed function: MoveFKButton
        function MoveFKButtonPushed(app, event)
%% Code modified 12/7 (12:32)

%%==========================================================
% MOVE FK
%
% Move the robot to the joint angles entered in the FK tab
%%==========================================================

%%----------------------------------------------------------
% Read values from the GUI
%%----------------------------------------------------------

theta = [...
    app.numTheta1.Value,...
    app.numTheta2.Value,...
    app.numTheta3.Value];

%%----------------------------------------------------------
% Check joint angle limits
%%----------------------------------------------------------

if ~CheckJointLimit(app,...
        theta(1),theta(2),theta(3))

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Joint angles exceed the allowed limits.',...
        'Joint Limit',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Compute forward kinematics
%%----------------------------------------------------------

try

    [x,y,z] = Delta_Forward_Kinematics(...
                theta(1),...
                theta(2),...
                theta(3));

catch ME

    uialert(app.DeltaRobotSimulationUIFigure,...
        ME.message,...
        'Forward Kinematics Error',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Check workspace
%%----------------------------------------------------------

if ~CheckWorkspace(app,x,y,z)

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Computed position is outside the workspace.',...
        'Workspace Error',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Update robot state
%%----------------------------------------------------------

UpdateCurrentState(...
    app,...
    x,y,z,...
    theta(1),...
    theta(2),...
    theta(3));

UpdateCurrentPositionPanel(app);

%%----------------------------------------------------------
% Send over UART (if connected)
%%----------------------------------------------------------

if app.IsConnected && ~isempty(app.SerialObj)

    packet = sprintf('FK,%.2f,%.2f,%.2f',...
        theta(1),...
        theta(2),...
        theta(3));

    try

        writeline(app.SerialObj,packet);

        app.LastPacket = packet;

        AppendLog(app,"TX : " + packet);

    catch ME

        AppendLog(app,"UART ERROR : " + string(ME.message));

        uialert(app.DeltaRobotSimulationUIFigure,...
            ME.message,...
            'UART Error',...
            'Icon','error');

    end

end

%%----------------------------------------------------------
% Report completion
%%----------------------------------------------------------

AppendLog(app,"Move FK Completed");
        end

        % Button pushed function: MoveIKButton
        function MoveIKButtonPushed(app, event)
%%==========================================================
% MOVE IK
%
% Move the robot to the coordinates entered in the IK tab
%%==========================================================

%%----------------------------------------------------------
% Read values from the GUI
%%----------------------------------------------------------

x = app.numXin.Value;
y = app.numYin.Value;
z = app.numZin.Value;

theta = [...
    app.numTheta1_out.Value,...
    app.numTheta2_out.Value,...
    app.numTheta3_out.Value];

%%----------------------------------------------------------
% Check that IK has been computed
%%----------------------------------------------------------

if any(isnan(theta))

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Compute inverse kinematics (IK) first.',...
        'Inverse Kinematics Error',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Check workspace
%%----------------------------------------------------------

if ~CheckWorkspace(app,x,y,z)

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Target position is outside the workspace.',...
        'Workspace Error',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Check joint angle limits
%%----------------------------------------------------------

if ~CheckJointLimit(app,...
        theta(1),...
        theta(2),...
        theta(3))

    uialert(app.DeltaRobotSimulationUIFigure,...
        'Joint angles exceed the allowed limits.',...
        'Joint Limit',...
        'Icon','error');

    return;

end

%%----------------------------------------------------------
% Update robot state
%%----------------------------------------------------------

UpdateCurrentState(...
    app,...
    x,y,z,...
    theta(1),...
    theta(2),...
    theta(3));

UpdateCurrentPositionPanel(app);

%%----------------------------------------------------------
% Send over UART (if connected)
%%----------------------------------------------------------

if app.IsConnected && ~isempty(app.SerialObj)

    packet = sprintf('IK,%.2f,%.2f,%.2f',...
        x,y,z);

    try

        writeline(app.SerialObj,packet);

        app.LastPacket = packet;

        AppendLog(app,"TX : " + packet);

    catch ME

        AppendLog(app,"UART ERROR : " + string(ME.message));

        uialert(app.DeltaRobotSimulationUIFigure,...
            ME.message,...
            'UART Error',...
            'Icon','error');

    end

end

%%----------------------------------------------------------
% Done
%%----------------------------------------------------------

AppendLog(app,"Move IK Completed");
        end

        % Button pushed function: CONNECTButton
        function CONNECTButtonPushed(app, event)
% Button pushed function: CONNECTButton
%%==========================================================
%% ALREADY CONNECTED
%%==========================================================

if app.IsConnected

    uialert(app.DeltaRobotSimulationUIFigure,...
        'UART is already connected.',...
        'Notice');

    return;

end

try

    %%======================================================
    %% READ PARAMETERS
    %%======================================================

    com  = strtrim(app.COMDropDown.Value);
    baud = str2double(app.BaudDropDown.Value);

    if isnan(baud)

        error('Invalid baud rate.');

    end

    %%======================================================
    %% CLOSE PREVIOUS SERIAL PORT
    %%======================================================

    if ~isempty(app.SerialObj)

        try
            configureCallback(app.SerialObj,"off");
        catch
        end

        try
            flush(app.SerialObj);
        catch
        end

        try
            delete(app.SerialObj);
        catch
        end

        app.SerialObj = [];

    end

    %%======================================================
    %% OPEN UART PORT
    %%======================================================

    app.SerialObj = serialport(com,baud);

    %%======================================================
    %% CONFIGURE UART
    %%======================================================

    % STM32 must terminate lines with LF (\n)
    configureTerminator(app.SerialObj,"CR/LF");

    % Read timeout
    app.SerialObj.Timeout = 2;

flush(app.SerialObj);

configureCallback( ...
    app.SerialObj,...
    "terminator",...
    @(src,event)ReceiveUART(app));

    %%======================================================
    %% UART RECEIVE CALLBACK
    %%======================================================

    configureCallback( ...
        app.SerialObj,...
        "terminator",...
        @(src,event)ReceiveUART(app));

    %%======================================================
    %% UPDATE STATE
    %%======================================================

    app.IsConnected = true;

    app.StatusLabel.Text = "Status : Connected";
    app.StatusLabel.FontColor = [0 0.6 0];

    AppendLog(app,...
        sprintf("UART Connected (%s @ %d)",...
        com,baud));

    %%======================================================
    %% NOTIFY USER
    %%======================================================

    uialert(app.DeltaRobotSimulationUIFigure,...
        sprintf("Connected successfully\n\nCOM : %s\nBaudrate : %d",...
        com,baud),...
        "Success",...
        "Icon","success");

catch ME

    %%======================================================
    %% CLOSE SERIAL PORT ON ERROR
    %%======================================================

    app.IsConnected = false;

    if ~isempty(app.SerialObj)

        try
            configureCallback(app.SerialObj,"off");
        catch
        end

        try
            flush(app.SerialObj);
        catch
        end

        try
            delete(app.SerialObj);
        catch
        end

        app.SerialObj = [];

    end

    %%======================================================
    %% RESET GUI
    %%======================================================

    app.StatusLabel.Text = "Status : Disconnected";
    app.StatusLabel.FontColor = [1 0 0];

    AppendLog(app,...
        "UART CONNECT ERROR : " + string(ME.message));

    %%======================================================
    %% SHOW ERROR
    %%======================================================

    uialert(app.DeltaRobotSimulationUIFigure,...
        ME.message,...
        "Connection Error",...
        "Icon","error");

end
        end

        % Button pushed function: DISCONNECTButton
        function DISCONNECTButtonPushed(app, event)
    % Nothing to do if not connected
if ~app.IsConnected
    return;
end

% Stop trajectory streaming before closing UART
StopTrajectoryRobot(app,false);

try

    %==========================
    % Disable the callback first
    %==========================
    if ~isempty(app.SerialObj)

        try
            configureCallback(app.SerialObj,"off");
        catch
        end

        pause(0.05);

        try
            delete(app.SerialObj);
        catch
        end

    end

catch ME

    AppendLog(app,['Disconnect Error : ' ME.message]);

end

%==========================
% Reset variables
%==========================
app.SerialObj = [];

app.IsConnected = false;

%==========================
% Update GUI
%==========================
app.StatusLabel.Text = "Status : Disconnected";

app.StatusLabel.FontColor = [1 0 0];

%==========================
% Write log
%==========================
AppendLog(app,"UART Disconnected");

uialert(app.DeltaRobotSimulationUIFigure,...
    'UART disconnected.',...
    'Disconnect',...
    'Icon','success');
        end

        % Button pushed function: SendButton
        % Button pushed function: SendButton
        function SendButtonPushed(app, event) %#ok<INUSD>
            if ~app.IsConnected || isempty(app.SerialObj)
                uialert(app.DeltaRobotSimulationUIFigure,...
                    'UART is not connected.','UART Error','Icon','warning');
                return;
            end
            if isempty(app.ModeButtonGroup.SelectedObject)
                uialert(app.DeltaRobotSimulationUIFigure,...
                    'No send mode selected.','Mode Error','Icon','warning');
                return;
            end

            mode = upper(strtrim(string(app.ModeButtonGroup.SelectedObject.Text)));
            switch mode
                case "FK"
                    theta = [app.numTheta1.Value,app.numTheta2.Value,app.numTheta3.Value];
                    if ~CheckJointLimit(app,theta(1),theta(2),theta(3))
                        uialert(app.DeltaRobotSimulationUIFigure,...
                            'Joint angles exceed the limits.','Joint Limit','Icon','error');
                        return;
                    end

                case "IK"
                    x = app.numXin.Value;
                    y = app.numYin.Value;
                    z = app.numZin.Value;
                    if ~CheckWorkspace(app,x,y,z)
                        uialert(app.DeltaRobotSimulationUIFigure,...
                            'Position is outside the workspace.','Workspace Error','Icon','error');
                        return;
                    end
                    try
                        [t1,t2,t3] = Delta_Inverse_Kinematics(x,y,z);
                    catch ME
                        uialert(app.DeltaRobotSimulationUIFigure,ME.message,...
                            'IK Error','Icon','error');
                        return;
                    end
                    if ~CheckJointLimit(app,t1,t2,t3)
                        uialert(app.DeltaRobotSimulationUIFigure,...
                            'IK solution exceeds the joint limits.','Joint Limit','Icon','error');
                        return;
                    end

                case "TRAJECTORY"
                    HandleTrajectorySend(app);
                    return;

                otherwise
                    uialert(app.DeltaRobotSimulationUIFigure,...
                        'Invalid mode.','Mode Error','Icon','error');
                    return;
            end

            packet = char(BuildPacket(app));
            if isempty(packet)
                uialert(app.DeltaRobotSimulationUIFigure,...
                    'Could not build packet.','Packet Error','Icon','warning');
                return;
            end

            try
                app.PacketTextArea.Value = {packet};
                writeline(app.SerialObj,packet);
                app.LastPacket = string(packet);
                AppendLog(app,"TX : " + string(packet));
            catch ME
                AppendLog(app,"TX ERROR : " + string(ME.message));
                uialert(app.DeltaRobotSimulationUIFigure,ME.message,...
                    'UART Error','Icon','error');
            end
        end
        % Button pushed function: StopRobotButton
        function StopRobotButtonPushed(app, event) %#ok<INUSD>
            app.HomeRunning = false;
            StopJog(app);
            StopTrajectoryRobot(app,true);
            app.RobotState = "IDLE";
            AppendLog(app,'Robot STOPPED');
        end

        function DeltaRobotSimulationUIFigureCloseRequest(app, event)
selection = uiconfirm(...
    app.DeltaRobotSimulationUIFigure,...
    'Are you sure you want to exit?',...
    'Exit',...
    'Options',{'Yes','No'},...
    'DefaultOption',2,...
    'CancelOption',2);

if ~strcmp(selection,'Yes')
    return;
end

% Safe shutdown
CloseApp(app);

% Delete the app
delete(app);
        end

        % Button pushed function: JogStopButton
        % Button pushed function: JogStopButton
        function JogStopButtonPushed(app, event) %#ok<INUSD>
            app.HomeRunning = false;
            StopJog(app);
            if app.IsConnected && ~isempty(app.SerialObj)
                try
                    writeline(app.SerialObj,'STOP');
                    AppendLog(app,'TX : STOP');
                catch ME
                    AppendLog(app,"UART ERROR : " + string(ME.message));
                end
            end
            app.EmergencyStop = false;
            app.RobotState = "IDLE";
            AppendLog(app,'JOG/HOME STOP');
        end

        function JogStepEditFieldValueChanged(app, event)
v = app.JogStepEditField.Value;

%==========================
% Default value
%==========================

if isempty(v) || isnan(v)
    v = 20;
end

if v <= 0
    v = 20;
end

%==========================
% Clamp to limit
%==========================

if v > 300
    v = 300;
end

app.JogLinearSpeed = v;
app.JogJointSpeed  = v;

app.JogStepEditField.Value = v;

AppendLog(app,sprintf("Jog Speed = %.1f mm/s",v));

        end

        % Button pushed function: JogHomeButton
        % Button pushed function: JogHomeButton
        function JogHomeButtonPushed(app, event) %#ok<INUSD>
            if ~app.JogEnable
                AppendLog(app,'HOME FAILED : Jog Disabled');
                return;
            end
            if app.TrajectoryRunning
                AppendLog(app,'HOME BLOCKED : Trajectory is running');
                return;
            end
            if app.HomeRunning
                return;
            end

            StopJog(app);
            app.EmergencyStop = false;
            app.HomeRunning = true;
            app.RobotState = "HOME";
            app.TargetTheta = app.HomeTheta;
            app.JogPeriodCount = 0;
            app.LastPacket = "";
            app.LastThetaSent = [999 999 999];

            if isempty(app.JogTimer) || ~isvalid(app.JogTimer)
                CreateJogTimer(app);
            end
            if isempty(app.JogTimer) || ~isvalid(app.JogTimer)
                app.HomeRunning = false;
                AppendLog(app,'HOME FAILED : Timer Invalid');
                return;
            end

            AppendLog(app,sprintf('HOME START : Target=[%.2f %.2f %.2f]',app.TargetTheta));
            if string(app.JogTimer.Running) == "off"
                start(app.JogTimer);
            end
        end

        function XPlusButtonValueChanged(app, event)
HandleJogButton(app,app.XPlusButton,"X+");
        end

        % Value changed function: XMinusButton
        function XMinusButtonValueChanged(app, event)
HandleJogButton(app,app.XMinusButton,"X-");
        end

        % Value changed function: YPlusButton
        function YPlusButtonValueChanged(app, event)
HandleJogButton(app,app.YPlusButton,"Y+");
        end

        % Value changed function: YMinusButton
        function YMinusButtonValueChanged(app, event)
HandleJogButton(app,app.YMinusButton,"Y-");
        end

        % Value changed function: ZPlusButton
        function ZPlusButtonValueChanged(app, event)
HandleJogButton(app,app.ZPlusButton,"Z+");
        end

        % Value changed function: ZMinusButton
        function ZMinusButtonValueChanged(app, event)
HandleJogButton(app,app.ZMinusButton,"Z-");
        end

        % Value changed function: Theta1PlusButton
        function Theta1PlusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta1PlusButton,"T1+");
        end

        % Value changed function: Theta2PlusButton
        function Theta2PlusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta2PlusButton,"T2+");
        end

        % Value changed function: Theta3PlusButton
        function Theta3PlusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta3PlusButton,"T3+");
        end

        % Value changed function: Theta1MinusButton
        function Theta1MinusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta1MinusButton,"T1-");
        end

        % Value changed function: Theta2MinusButton
        function Theta2MinusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta2MinusButton,"T2-");
        end

        % Value changed function: Theta3MinusButton
        function Theta3MinusButtonValueChanged(app, event)
HandleJogButton(app,app.Theta3MinusButton,"T3-");
        end

        % Value changed function: JogSwitch
        function JogSwitchValueChanged(app, event)
%%==========================================================
% JOG SWITCH
%%==========================================================

value = upper(string(app.JogSwitch.Value));

switch value

    %======================================================
    % JOG ON
    %======================================================
    case "ON"

        app.JogEnable = true;

        % Apply the current mode
        JogModeSwitchValueChanged(app,[]);

        % Update GUI
        UpdateCurrentPositionPanel(app);

        AppendLog(app,"JOG ENABLE");

    %======================================================
    % JOG OFF
    %======================================================
    otherwise

        % Stop the robot first
        StopJog(app);

        % Then disable JOG
        app.JogEnable = false;

        % Disable all jog buttons
        app.XPlusButton.Enable = "off";
        app.XMinusButton.Enable = "off";

        app.YPlusButton.Enable = "off";
        app.YMinusButton.Enable = "off";

        app.ZPlusButton.Enable = "off";
        app.ZMinusButton.Enable = "off";

        app.Theta1PlusButton.Enable = "off";
        app.Theta1MinusButton.Enable = "off";

        app.Theta2PlusButton.Enable = "off";
        app.Theta2MinusButton.Enable = "off";

        app.Theta3PlusButton.Enable = "off";
        app.Theta3MinusButton.Enable = "off";

        AppendLog(app,"JOG DISABLE");

end
        end

        % Value changed function: JogModeSwitch
        function JogModeSwitchValueChanged(app, event)
%%==========================================================
% JOG MODE SWITCH
%%==========================================================

%%----------------------------------------------------------
% READ MODE
%%----------------------------------------------------------

mode = string(upper(app.JogModeSwitch.Value));

app.JogMode = mode;

%%----------------------------------------------------------
% STOP ANY ACTIVE JOG
%%----------------------------------------------------------

StopJog(app);

%%----------------------------------------------------------
% RESET ALL STATE BUTTONS
%%----------------------------------------------------------

app.XPlusButton.Value = false;
app.XMinusButton.Value = false;

app.YPlusButton.Value = false;
app.YMinusButton.Value = false;

app.ZPlusButton.Value = false;
app.ZMinusButton.Value = false;

app.Theta1PlusButton.Value = false;
app.Theta1MinusButton.Value = false;

app.Theta2PlusButton.Value = false;
app.Theta2MinusButton.Value = false;

app.Theta3PlusButton.Value = false;
app.Theta3MinusButton.Value = false;

%%----------------------------------------------------------
% IF JOG IS OFF
%%----------------------------------------------------------

if ~app.JogEnable

    AppendLog(app,"Mode : " + mode);

    return;

end

%%----------------------------------------------------------
% SWITCH MODE
%%----------------------------------------------------------

switch mode

    %======================================================
    % XYZ MODE
    %======================================================
    case "XYZ"

        % XYZ
        app.XPlusButton.Enable = "on";
        app.XMinusButton.Enable = "on";

        app.YPlusButton.Enable = "on";
        app.YMinusButton.Enable = "on";

        app.ZPlusButton.Enable = "on";
        app.ZMinusButton.Enable = "on";

        % JOINT
        app.Theta1PlusButton.Enable = "off";
        app.Theta1MinusButton.Enable = "off";

        app.Theta2PlusButton.Enable = "off";
        app.Theta2MinusButton.Enable = "off";

        app.Theta3PlusButton.Enable = "off";
        app.Theta3MinusButton.Enable = "off";

        AppendLog(app,"Mode : XYZ");

    %======================================================
    % JOINT MODE
    %======================================================
    case "JOINT"

        % XYZ
        app.XPlusButton.Enable = "off";
        app.XMinusButton.Enable = "off";

        app.YPlusButton.Enable = "off";
        app.YMinusButton.Enable = "off";

        app.ZPlusButton.Enable = "off";
        app.ZMinusButton.Enable = "off";

        % JOINT
        app.Theta1PlusButton.Enable = "on";
        app.Theta1MinusButton.Enable = "on";

        app.Theta2PlusButton.Enable = "on";
        app.Theta2MinusButton.Enable = "on";

        app.Theta3PlusButton.Enable = "on";
        app.Theta3MinusButton.Enable = "on";

        AppendLog(app,"Mode : JOINT");

end
        end
        % Button pushed function: TrajectorySpeedDownButton
        function TrajectorySpeedDownButtonPushed(app, event) %#ok<INUSD>
            DecreaseTrajectorySpeed(app);
        end

        % Button pushed function: TrajectorySpeedUpButton
        function TrajectorySpeedUpButtonPushed(app, event) %#ok<INUSD>
            IncreaseTrajectorySpeed(app);
        end
    end

    % Component initialization
    methods (Access = private)

        % Create UIFigure and components
        function createComponents(app)

            % Get the file path for locating images
            pathToMLAPP = fileparts(mfilename('fullpath'));

            % Create DeltaRobotSimulationUIFigure and hide until all components are created
            app.DeltaRobotSimulationUIFigure = uifigure('Visible', 'off');
            app.DeltaRobotSimulationUIFigure.Position = [100 100 736 1000];
            app.DeltaRobotSimulationUIFigure.Name = 'Delta Robot Simulation';
            app.DeltaRobotSimulationUIFigure.Theme = 'light';
            app.DeltaRobotSimulationUIFigure.CloseRequestFcn = createCallbackFcn(app, @DeltaRobotSimulationUIFigureCloseRequest, true);

            % Create Image
            app.Image = uiimage(app.DeltaRobotSimulationUIFigure);
            app.Image.Position = [20 860 125 125];
            % Logo images are not distributed with the repository; load them only if present.
            logoFile = fullfile(pathToMLAPP, 'logo', 'Logo-DH-Phenikaa-V-Wh-1024x702.png');
            if isfile(logoFile)
                app.Image.ImageSource = logoFile;
            end

            % Create Image2
            app.Image2 = uiimage(app.DeltaRobotSimulationUIFigure);
            app.Image2.Position = [700 860 125 125];
            logoFile = fullfile(pathToMLAPP, 'logo', 'khoa.jpg');
            if isfile(logoFile)
                app.Image2.ImageSource = logoFile;
            end

            % Create DELTAROBOTSIMULATIONLabel
            app.DELTAROBOTSIMULATIONLabel = uilabel(app.DeltaRobotSimulationUIFigure);
            app.DELTAROBOTSIMULATIONLabel.BackgroundColor = [1 1 1];
            app.DELTAROBOTSIMULATIONLabel.FontName = 'Arial';
            app.DELTAROBOTSIMULATIONLabel.FontSize = 36;
            app.DELTAROBOTSIMULATIONLabel.FontWeight = 'bold';
            app.DELTAROBOTSIMULATIONLabel.FontColor = [0 0 1];
            app.DELTAROBOTSIMULATIONLabel.Position = [176 831 500 47];
            app.DELTAROBOTSIMULATIONLabel.Text = 'DELTA ROBOT SIMULATION';

            % Create TabGroup
            app.TabGroup = uitabgroup(app.DeltaRobotSimulationUIFigure);
            app.TabGroup.Position = [26 100 800 720];

            % Create KinematicsTab
            app.KinematicsTab = uitab(app.TabGroup);
            app.KinematicsTab.Title = 'KINEMATICS';
            app.KinematicsTab.ForegroundColor = [0 0 1];

            % Create FORWARDKINEMATICSPanel
            app.FORWARDKINEMATICSPanel = uipanel(app.KinematicsTab);
            app.FORWARDKINEMATICSPanel.BorderColor = [0.149 0.149 0.149];
            app.FORWARDKINEMATICSPanel.ForegroundColor = [0.949 0.4039 0.7725];
            app.FORWARDKINEMATICSPanel.HighlightColor = [0.149 0.149 0.149];
            app.FORWARDKINEMATICSPanel.BorderWidth = 2;
            app.FORWARDKINEMATICSPanel.TitlePosition = 'centertop';
            app.FORWARDKINEMATICSPanel.Title = 'FORWARD KINEMATICS';
            app.FORWARDKINEMATICSPanel.FontName = 'Arial';
            app.FORWARDKINEMATICSPanel.FontWeight = 'bold';
            app.FORWARDKINEMATICSPanel.FontSize = 16;
            app.FORWARDKINEMATICSPanel.Position = [40 89 330 550];

            % Create JointAngleInputLabel
            app.JointAngleInputLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.JointAngleInputLabel.HorizontalAlignment = 'center';
            app.JointAngleInputLabel.FontName = 'Arial';
            app.JointAngleInputLabel.FontSize = 16;
            app.JointAngleInputLabel.FontWeight = 'bold';
            app.JointAngleInputLabel.Position = [18 457 135 22];
            app.JointAngleInputLabel.Text = 'Joint Angle Input';

            % Create degLabel
            app.degLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.degLabel.FontName = 'Arial';
            app.degLabel.FontSize = 16;
            app.degLabel.Position = [52 408 68 32];
            app.degLabel.Text = 'T1 (deg)';

            % Create degLabel_2
            app.degLabel_2 = uilabel(app.FORWARDKINEMATICSPanel);
            app.degLabel_2.FontName = 'Arial';
            app.degLabel_2.FontSize = 16;
            app.degLabel_2.Position = [52 372 65 22];
            app.degLabel_2.Text = 'T2 (deg)';

            % Create degLabel_3
            app.degLabel_3 = uilabel(app.FORWARDKINEMATICSPanel);
            app.degLabel_3.FontName = 'Arial';
            app.degLabel_3.FontSize = 16;
            app.degLabel_3.Position = [52 330 65 22];
            app.degLabel_3.Text = 'T3 (deg)';

            % Create numTheta1
            app.numTheta1 = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numTheta1.Limits = [-50 30];
            app.numTheta1.HorizontalAlignment = 'center';
            app.numTheta1.FontSize = 13;
            app.numTheta1.FontWeight = 'bold';
            app.numTheta1.FontColor = [0 0 1];
            app.numTheta1.Position = [176 414 100 22];

            % Create numTheta2
            app.numTheta2 = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numTheta2.Limits = [-50 30];
            app.numTheta2.HorizontalAlignment = 'center';
            app.numTheta2.FontSize = 13;
            app.numTheta2.FontWeight = 'bold';
            app.numTheta2.FontColor = [0 0 1];
            app.numTheta2.Position = [176 372 100 22];

            % Create numTheta3
            app.numTheta3 = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numTheta3.Limits = [-50 30];
            app.numTheta3.HorizontalAlignment = 'center';
            app.numTheta3.FontSize = 13;
            app.numTheta3.FontWeight = 'bold';
            app.numTheta3.FontColor = [0 0 1];
            app.numTheta3.Position = [176 330 100 22];

            % Create CALCULATEFKButton
            app.CALCULATEFKButton = uibutton(app.FORWARDKINEMATICSPanel, 'push');
            app.CALCULATEFKButton.ButtonPushedFcn = createCallbackFcn(app, @CALCULATEFKButtonPushed, true);
            app.CALCULATEFKButton.BackgroundColor = [1 0.9098 0.3922];
            app.CALCULATEFKButton.FontName = 'Arial';
            app.CALCULATEFKButton.FontSize = 14;
            app.CALCULATEFKButton.FontWeight = 'bold';
            app.CALCULATEFKButton.FontColor = [0 0 1];
            app.CALCULATEFKButton.Position = [40 246 122 25];
            app.CALCULATEFKButton.Text = 'CALCULATE FK';

            % Create EndEffectorPositionLabel
            app.EndEffectorPositionLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.EndEffectorPositionLabel.HorizontalAlignment = 'center';
            app.EndEffectorPositionLabel.FontName = 'Arial';
            app.EndEffectorPositionLabel.FontSize = 16;
            app.EndEffectorPositionLabel.FontWeight = 'bold';
            app.EndEffectorPositionLabel.Position = [13 180 177 22];
            app.EndEffectorPositionLabel.Text = 'End - Effector Position';

            % Create XmmLabel
            app.XmmLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.XmmLabel.FontName = 'Arial';
            app.XmmLabel.FontSize = 16;
            app.XmmLabel.Position = [52 134 68 32];
            app.XmmLabel.Text = 'X (mm)';

            % Create YmmLabel
            app.YmmLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.YmmLabel.FontName = 'Arial';
            app.YmmLabel.FontSize = 16;
            app.YmmLabel.Position = [52 98 57 22];
            app.YmmLabel.Text = 'Y (mm)';

            % Create ZmmLabel
            app.ZmmLabel = uilabel(app.FORWARDKINEMATICSPanel);
            app.ZmmLabel.FontName = 'Arial';
            app.ZmmLabel.FontSize = 16;
            app.ZmmLabel.Position = [52 56 57 22];
            app.ZmmLabel.Text = 'Z (mm)';

            % Create numX
            app.numX = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numX.Editable = 'off';
            app.numX.HorizontalAlignment = 'center';
            app.numX.FontSize = 13;
            app.numX.FontWeight = 'bold';
            app.numX.FontColor = [0 0 1];
            app.numX.Position = [176 140 100 22];

            % Create numY
            app.numY = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numY.Editable = 'off';
            app.numY.HorizontalAlignment = 'center';
            app.numY.FontSize = 13;
            app.numY.FontWeight = 'bold';
            app.numY.FontColor = [0 0 1];
            app.numY.Position = [176 98 100 22];

            % Create numZ
            app.numZ = uieditfield(app.FORWARDKINEMATICSPanel, 'numeric');
            app.numZ.Editable = 'off';
            app.numZ.HorizontalAlignment = 'center';
            app.numZ.FontSize = 13;
            app.numZ.FontWeight = 'bold';
            app.numZ.FontColor = [0 0 1];
            app.numZ.Position = [176 56 100 22];

            % Create MoveFKButton
            app.MoveFKButton = uibutton(app.FORWARDKINEMATICSPanel, 'push');
            app.MoveFKButton.ButtonPushedFcn = createCallbackFcn(app, @MoveFKButtonPushed, true);
            app.MoveFKButton.BackgroundColor = [0 1 0];
            app.MoveFKButton.FontName = 'Arial';
            app.MoveFKButton.FontSize = 13;
            app.MoveFKButton.FontWeight = 'bold';
            app.MoveFKButton.Position = [187 247 104 24];
            app.MoveFKButton.Text = 'MOVE ROBOT';

            % Create INVERSEKINEMATICSPanel
            app.INVERSEKINEMATICSPanel = uipanel(app.KinematicsTab);
            app.INVERSEKINEMATICSPanel.BorderColor = [0.149 0.149 0.149];
            app.INVERSEKINEMATICSPanel.ForegroundColor = [0.949 0.4039 0.7725];
            app.INVERSEKINEMATICSPanel.HighlightColor = [0.149 0.149 0.149];
            app.INVERSEKINEMATICSPanel.BorderWidth = 2;
            app.INVERSEKINEMATICSPanel.TitlePosition = 'centertop';
            app.INVERSEKINEMATICSPanel.Title = 'INVERSE KINEMATICS';
            app.INVERSEKINEMATICSPanel.FontName = 'Arial';
            app.INVERSEKINEMATICSPanel.FontWeight = 'bold';
            app.INVERSEKINEMATICSPanel.FontSize = 16;
            app.INVERSEKINEMATICSPanel.Position = [433 92 330 550];

            % Create TargetPositionLabel
            app.TargetPositionLabel = uilabel(app.INVERSEKINEMATICSPanel);
            app.TargetPositionLabel.HorizontalAlignment = 'center';
            app.TargetPositionLabel.FontName = 'Arial';
            app.TargetPositionLabel.FontSize = 16;
            app.TargetPositionLabel.FontWeight = 'bold';
            app.TargetPositionLabel.Position = [29 454 120 22];
            app.TargetPositionLabel.Text = 'Target Position';

            % Create XmmLabel_3
            app.XmmLabel_3 = uilabel(app.INVERSEKINEMATICSPanel);
            app.XmmLabel_3.FontName = 'Arial';
            app.XmmLabel_3.FontSize = 16;
            app.XmmLabel_3.Position = [55 405 68 32];
            app.XmmLabel_3.Text = 'X (mm)';

            % Create YmmLabel_3
            app.YmmLabel_3 = uilabel(app.INVERSEKINEMATICSPanel);
            app.YmmLabel_3.FontName = 'Arial';
            app.YmmLabel_3.FontSize = 16;
            app.YmmLabel_3.Position = [55 369 57 22];
            app.YmmLabel_3.Text = 'Y (mm)';

            % Create ZmmLabel_3
            app.ZmmLabel_3 = uilabel(app.INVERSEKINEMATICSPanel);
            app.ZmmLabel_3.FontName = 'Arial';
            app.ZmmLabel_3.FontSize = 16;
            app.ZmmLabel_3.Position = [55 327 57 22];
            app.ZmmLabel_3.Text = 'Z (mm)';

            % Create numXin
            app.numXin = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numXin.HorizontalAlignment = 'center';
            app.numXin.FontSize = 13;
            app.numXin.FontWeight = 'bold';
            app.numXin.FontColor = [0 0 1];
            app.numXin.Position = [179 411 100 22];

            % Create numYin
            app.numYin = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numYin.HorizontalAlignment = 'center';
            app.numYin.FontSize = 13;
            app.numYin.FontWeight = 'bold';
            app.numYin.FontColor = [0 0 1];
            app.numYin.Position = [179 369 100 22];

            % Create numZin
            app.numZin = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numZin.Limits = [-Inf 0];
            app.numZin.HorizontalAlignment = 'center';
            app.numZin.FontSize = 13;
            app.numZin.FontWeight = 'bold';
            app.numZin.FontColor = [0 0 1];
            app.numZin.Position = [179 327 100 22];

            % Create CALCULATEIKButton
            app.CALCULATEIKButton = uibutton(app.INVERSEKINEMATICSPanel, 'push');
            app.CALCULATEIKButton.ButtonPushedFcn = createCallbackFcn(app, @CALCULATEIKButtonPushed, true);
            app.CALCULATEIKButton.BackgroundColor = [1 0.9098 0.3922];
            app.CALCULATEIKButton.FontName = 'Arial';
            app.CALCULATEIKButton.FontSize = 14;
            app.CALCULATEIKButton.FontWeight = 'bold';
            app.CALCULATEIKButton.FontColor = [0 0 1];
            app.CALCULATEIKButton.Position = [41 243 117 25];
            app.CALCULATEIKButton.Text = 'CALCULATE IK';

            % Create JointAnglesLabel
            app.JointAnglesLabel = uilabel(app.INVERSEKINEMATICSPanel);
            app.JointAnglesLabel.HorizontalAlignment = 'center';
            app.JointAnglesLabel.FontName = 'Arial';
            app.JointAnglesLabel.FontSize = 16;
            app.JointAnglesLabel.FontWeight = 'bold';
            app.JointAnglesLabel.Position = [29 177 100 22];
            app.JointAnglesLabel.Text = 'Joint Angles';

            % Create degLabel_4
            app.degLabel_4 = uilabel(app.INVERSEKINEMATICSPanel);
            app.degLabel_4.FontName = 'Arial';
            app.degLabel_4.FontSize = 16;
            app.degLabel_4.Position = [55 131 68 32];
            app.degLabel_4.Text = 'T1 (deg)';

            % Create degLabel_5
            app.degLabel_5 = uilabel(app.INVERSEKINEMATICSPanel);
            app.degLabel_5.FontName = 'Arial';
            app.degLabel_5.FontSize = 16;
            app.degLabel_5.Position = [55 95 65 22];
            app.degLabel_5.Text = 'T2 (deg)';

            % Create degLabel_6
            app.degLabel_6 = uilabel(app.INVERSEKINEMATICSPanel);
            app.degLabel_6.FontName = 'Arial';
            app.degLabel_6.FontSize = 16;
            app.degLabel_6.Position = [55 53 65 22];
            app.degLabel_6.Text = 'T3 (deg)';

            % Create numTheta1_out
            app.numTheta1_out = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numTheta1_out.Editable = 'off';
            app.numTheta1_out.HorizontalAlignment = 'center';
            app.numTheta1_out.FontSize = 13;
            app.numTheta1_out.FontWeight = 'bold';
            app.numTheta1_out.FontColor = [0 0 1];
            app.numTheta1_out.Position = [179 137 100 22];

            % Create numTheta2_out
            app.numTheta2_out = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numTheta2_out.Editable = 'off';
            app.numTheta2_out.HorizontalAlignment = 'center';
            app.numTheta2_out.FontSize = 13;
            app.numTheta2_out.FontWeight = 'bold';
            app.numTheta2_out.FontColor = [0 0 1];
            app.numTheta2_out.Position = [179 53 100 22];

            % Create numTheta3_out
            app.numTheta3_out = uieditfield(app.INVERSEKINEMATICSPanel, 'numeric');
            app.numTheta3_out.Editable = 'off';
            app.numTheta3_out.HorizontalAlignment = 'center';
            app.numTheta3_out.FontSize = 13;
            app.numTheta3_out.FontWeight = 'bold';
            app.numTheta3_out.FontColor = [0 0 1];
            app.numTheta3_out.Position = [179 94 100 22];

            % Create MoveIKButton
            app.MoveIKButton = uibutton(app.INVERSEKINEMATICSPanel, 'push');
            app.MoveIKButton.ButtonPushedFcn = createCallbackFcn(app, @MoveIKButtonPushed, true);
            app.MoveIKButton.BackgroundColor = [0 1 0];
            app.MoveIKButton.FontName = 'Arial';
            app.MoveIKButton.FontSize = 13;
            app.MoveIKButton.FontWeight = 'bold';
            app.MoveIKButton.Position = [189 244 104 24];
            app.MoveIKButton.Text = 'MOVE ROBOT';

            % Create SimulationTab
            app.SimulationTab = uitab(app.TabGroup);
            app.SimulationTab.Title = 'SIMULATION';
            app.SimulationTab.ForegroundColor = [0 0 1];

            % Create UIAxes
            app.UIAxes = uiaxes(app.SimulationTab);
            title(app.UIAxes, 'Title')
            xlabel(app.UIAxes, 'X')
            ylabel(app.UIAxes, 'Y')
            zlabel(app.UIAxes, 'Z')
            app.UIAxes.Position = [1 555 2 2];

            % Create TrajectoryParamsPanel
            app.TrajectoryParamsPanel = uipanel(app.SimulationTab);
            app.TrajectoryParamsPanel.BorderColor = [0 0 0];
            app.TrajectoryParamsPanel.ForegroundColor = [0.8196 0.0157 0.5451];
            app.TrajectoryParamsPanel.HighlightColor = [0 0 0];
            app.TrajectoryParamsPanel.BorderWidth = 2;
            app.TrajectoryParamsPanel.TitlePosition = 'centertop';
            app.TrajectoryParamsPanel.Title = 'TRAJECTORY PARAMETERS';
            app.TrajectoryParamsPanel.FontName = 'Arial';
            app.TrajectoryParamsPanel.FontWeight = 'bold';
            app.TrajectoryParamsPanel.FontSize = 16;
            app.TrajectoryParamsPanel.Position = [38 63 330 387];

            % Create HeightHmmLabel
            app.HeightHmmLabel = uilabel(app.TrajectoryParamsPanel);
            app.HeightHmmLabel.FontName = 'Arial';
            app.HeightHmmLabel.FontSize = 13;
            app.HeightHmmLabel.Position = [22 249 110 22];
            app.HeightHmmLabel.Text = 'Height H (mm)';

            % Create HeightEditField
            app.HeightEditField = uieditfield(app.TrajectoryParamsPanel, 'numeric');
            app.HeightEditField.HorizontalAlignment = 'center';
            app.HeightEditField.FontSize = 13;
            app.HeightEditField.FontWeight = 'bold';
            app.HeightEditField.FontColor = [0 0 1];
            app.HeightEditField.Position = [208 249 86 22];

            % Create SizeLmmLabel
            app.SizeLmmLabel = uilabel(app.TrajectoryParamsPanel);
            app.SizeLmmLabel.FontName = 'Arial';
            app.SizeLmmLabel.FontSize = 13;
            app.SizeLmmLabel.Position = [22 187 163 22];
            app.SizeLmmLabel.Text = 'Trajectory size L (mm)';

            % Create LengthEditField
            app.LengthEditField = uieditfield(app.TrajectoryParamsPanel, 'numeric');
            app.LengthEditField.HorizontalAlignment = 'center';
            app.LengthEditField.FontSize = 13;
            app.LengthEditField.FontWeight = 'bold';
            app.LengthEditField.FontColor = [0 0 1];
            app.LengthEditField.Position = [208 187 86 22];

            % Create TrajectoryTypeDropDownLabel
            app.TrajectoryTypeDropDownLabel = uilabel(app.TrajectoryParamsPanel);
            app.TrajectoryTypeDropDownLabel.HorizontalAlignment = 'center';
            app.TrajectoryTypeDropDownLabel.FontSize = 13;
            app.TrajectoryTypeDropDownLabel.Position = [24 124 79 22];
            app.TrajectoryTypeDropDownLabel.Text = 'Trajectory type';

            % Create TrajectoryDropDown
            app.TrajectoryDropDown = uidropdown(app.TrajectoryParamsPanel);
            app.TrajectoryDropDown.Items = {'Circle', 'Triangle', 'Square'};
            app.TrajectoryDropDown.FontName = 'Arial';
            app.TrajectoryDropDown.FontSize = 13;
            app.TrajectoryDropDown.FontWeight = 'bold';
            app.TrajectoryDropDown.FontColor = [0 0 1];
            app.TrajectoryDropDown.BackgroundColor = [1 1 0];
            app.TrajectoryDropDown.Position = [210 124 87 22];
            app.TrajectoryDropDown.Value = 'Circle';

            % Create RunButton
            app.RunButton = uibutton(app.TrajectoryParamsPanel, 'push');
            app.RunButton.ButtonPushedFcn = createCallbackFcn(app, @RunButtonPushed, true);
            app.RunButton.BackgroundColor = [0.1843 0.7451 0.9373];
            app.RunButton.FontSize = 18;
            app.RunButton.FontWeight = 'bold';
            app.RunButton.FontColor = [1 1 1];
            app.RunButton.Position = [62 28 193 45];
            app.RunButton.Text = 'RUN SIMULATION';

            % Create SimControlPanel
            app.SimControlPanel = uipanel(app.SimulationTab);
            app.SimControlPanel.BorderColor = [0 0 0];
            app.SimControlPanel.ForegroundColor = [0.8196 0.0157 0.5451];
            app.SimControlPanel.HighlightColor = [0 0 0];
            app.SimControlPanel.BorderWidth = 2;
            app.SimControlPanel.TitlePosition = 'centertop';
            app.SimControlPanel.Title = 'CONTROL';
            app.SimControlPanel.FontName = 'Arial';
            app.SimControlPanel.FontWeight = 'bold';
            app.SimControlPanel.FontSize = 16;
            app.SimControlPanel.Position = [38 499 330 170];

            % Create StartButton
            app.StartButton = uibutton(app.SimControlPanel, 'push');
            app.StartButton.ButtonPushedFcn = createCallbackFcn(app, @StartButtonPushed, true);
            app.StartButton.BackgroundColor = [1 1 1];
            app.StartButton.FontSize = 18;
            app.StartButton.FontWeight = 'bold';
            app.StartButton.FontColor = [0.2863 0.8588 0.251];
            app.StartButton.Position = [23 79 130 40];
            app.StartButton.Text = 'START';

            % Create StopButton
            app.StopButton = uibutton(app.SimControlPanel, 'push');
            app.StopButton.ButtonPushedFcn = createCallbackFcn(app, @StopButtonPushed, true);
            app.StopButton.BackgroundColor = [1 1 1];
            app.StopButton.FontSize = 18;
            app.StopButton.FontWeight = 'bold';
            app.StopButton.FontColor = [1 0 0];
            app.StopButton.Position = [176 79 130 40];
            app.StopButton.Text = 'STOP';

            % Create ResetButton
            app.ResetButton = uibutton(app.SimControlPanel, 'push');
            app.ResetButton.ButtonPushedFcn = createCallbackFcn(app, @ResetButtonPushed, true);
            app.ResetButton.BackgroundColor = [1 1 1];
            app.ResetButton.FontSize = 18;
            app.ResetButton.FontWeight = 'bold';
            app.ResetButton.FontColor = [0.9294 0.6941 0.1255];
            app.ResetButton.Position = [20 18 130 40];
            app.ResetButton.Text = 'RESET';

            % Create ResultsPanel
            app.ResultsPanel = uipanel(app.SimulationTab);
            app.ResultsPanel.ForegroundColor = [0.8196 0.0157 0.5451];
            app.ResultsPanel.BorderWidth = 2;
            app.ResultsPanel.TitlePosition = 'centertop';
            app.ResultsPanel.Title = 'RESULTS';
            app.ResultsPanel.FontName = 'Arial';
            app.ResultsPanel.FontWeight = 'bold';
            app.ResultsPanel.FontSize = 16;
            app.ResultsPanel.Position = [412 64 350 605];

            % Create TrajectoryAxes
            app.TrajectoryAxes = uiaxes(app.ResultsPanel);
            title(app.TrajectoryAxes, 'End-effector trajectory')
            xlabel(app.TrajectoryAxes, 'X(mm)')
            ylabel(app.TrajectoryAxes, 'Y(mm)')
            zlabel(app.TrajectoryAxes, 'Z')
            app.TrajectoryAxes.Position = [40 10 274 219];

            % Create ThetaAxes
            app.ThetaAxes = uiaxes(app.ResultsPanel);
            title(app.ThetaAxes, 'Joint angles')
            xlabel(app.ThetaAxes, 'Time')
            ylabel(app.ThetaAxes, 'theta(deg)')
            zlabel(app.ThetaAxes, 'Z')
            app.ThetaAxes.Position = [40 252 274 211];

            % Create COMMUNICATIONTab
            app.COMMUNICATIONTab = uitab(app.TabGroup);
            app.COMMUNICATIONTab.Title = 'COMMUNICATION';
            app.COMMUNICATIONTab.ForegroundColor = [0 0 1];

            % Create COMPORTDropDownLabel
            app.COMPORTDropDownLabel = uilabel(app.COMMUNICATIONTab);
            app.COMPORTDropDownLabel.BackgroundColor = [0.9412 0.9412 0.9412];
            app.COMPORTDropDownLabel.HorizontalAlignment = 'center';
            app.COMPORTDropDownLabel.FontSize = 14;
            app.COMPORTDropDownLabel.FontWeight = 'bold';
            app.COMPORTDropDownLabel.FontColor = [0 0 0];
            app.COMPORTDropDownLabel.Position = [49 616 115 40];
            app.COMPORTDropDownLabel.Text = 'COM PORT';

            % Create COMDropDown
            app.COMDropDown = uidropdown(app.COMMUNICATIONTab);
            app.COMDropDown.Items = {'COM1', 'COM2', 'COM3', 'COM4', 'COM5', 'COM6', 'COM7', 'COM8', 'COM9', 'COM10'};
            app.COMDropDown.FontSize = 14;
            app.COMDropDown.FontWeight = 'bold';
            app.COMDropDown.FontColor = [0 0 1];
            app.COMDropDown.BackgroundColor = [0.4235 0.9569 1];
            app.COMDropDown.Position = [164 616 90 40];
            app.COMDropDown.Value = 'COM7';

            % Create BaudrateDropDownLabel
            app.BaudrateDropDownLabel = uilabel(app.COMMUNICATIONTab);
            app.BaudrateDropDownLabel.BackgroundColor = [0.9412 0.9412 0.9412];
            app.BaudrateDropDownLabel.HorizontalAlignment = 'center';
            app.BaudrateDropDownLabel.FontSize = 14;
            app.BaudrateDropDownLabel.FontWeight = 'bold';
            app.BaudrateDropDownLabel.Position = [50 556 115 40];
            app.BaudrateDropDownLabel.Text = 'Baudrate';

            % Create BaudDropDown
            app.BaudDropDown = uidropdown(app.COMMUNICATIONTab);
            app.BaudDropDown.Items = {'9600', '19200', '38400', '57600', '115200'};
            app.BaudDropDown.FontSize = 14;
            app.BaudDropDown.FontWeight = 'bold';
            app.BaudDropDown.FontColor = [0 0 1];
            app.BaudDropDown.BackgroundColor = [0 1 1];
            app.BaudDropDown.Position = [165 556 89 40];
            app.BaudDropDown.Value = '115200';

            % Create StatusLabel
            app.StatusLabel = uilabel(app.COMMUNICATIONTab);
            app.StatusLabel.BackgroundColor = [0.9412 0.9412 0.9412];
            app.StatusLabel.HorizontalAlignment = 'center';
            app.StatusLabel.FontSize = 14;
            app.StatusLabel.FontWeight = 'bold';
            app.StatusLabel.FontColor = [0.8196 0.0157 0.5451];
            app.StatusLabel.Position = [52 487 203 44];
            app.StatusLabel.Text = 'Status : Disconnected';

            % Create CONNECTButton
            app.CONNECTButton = uibutton(app.COMMUNICATIONTab, 'push');
            app.CONNECTButton.ButtonPushedFcn = createCallbackFcn(app, @CONNECTButtonPushed, true);
            app.CONNECTButton.BackgroundColor = [0 1 0];
            app.CONNECTButton.FontSize = 14;
            app.CONNECTButton.FontWeight = 'bold';
            app.CONNECTButton.Position = [45 433 100 25];
            app.CONNECTButton.Text = 'CONNECT';

            % Create DISCONNECTButton
            app.DISCONNECTButton = uibutton(app.COMMUNICATIONTab, 'push');
            app.DISCONNECTButton.ButtonPushedFcn = createCallbackFcn(app, @DISCONNECTButtonPushed, true);
            app.DISCONNECTButton.BackgroundColor = [1 1 1];
            app.DISCONNECTButton.FontSize = 14;
            app.DISCONNECTButton.FontWeight = 'bold';
            app.DISCONNECTButton.FontColor = [1 0 0];
            app.DISCONNECTButton.Position = [155 433 108 25];
            app.DISCONNECTButton.Text = 'DISCONNECT';

            % Create ModeButtonGroup
            app.ModeButtonGroup = uibuttongroup(app.COMMUNICATIONTab);
            app.ModeButtonGroup.BorderColor = [0 0 0];
            app.ModeButtonGroup.HighlightColor = [0 0 0];
            app.ModeButtonGroup.BorderWidth = 2;
            app.ModeButtonGroup.TitlePosition = 'centertop';
            app.ModeButtonGroup.Title = 'Mode';
            app.ModeButtonGroup.FontWeight = 'bold';
            app.ModeButtonGroup.FontSize = 14;
            app.ModeButtonGroup.Position = [49 239 207 169];

            % Create FKButton
            app.FKButton = uiradiobutton(app.ModeButtonGroup);
            app.FKButton.Text = 'FK';
            app.FKButton.FontSize = 14;
            app.FKButton.FontWeight = 'bold';
            app.FKButton.Position = [16 107 89 32];
            app.FKButton.Value = true;

            % Create IKButton
            app.IKButton = uiradiobutton(app.ModeButtonGroup);
            app.IKButton.Text = 'IK';
            app.IKButton.FontSize = 14;
            app.IKButton.FontWeight = 'bold';
            app.IKButton.Position = [17 63 88 36];

            % Create TrajectoryButton
            app.TrajectoryButton = uiradiobutton(app.ModeButtonGroup);
            app.TrajectoryButton.Text = 'Trajectory';
            app.TrajectoryButton.FontSize = 14;
            app.TrajectoryButton.FontWeight = 'bold';
            app.TrajectoryButton.Position = [17 18 88 36];

            % Create SendButton
            app.SendButton = uibutton(app.COMMUNICATIONTab, 'push');
            app.SendButton.ButtonPushedFcn = createCallbackFcn(app, @SendButtonPushed, true);
            app.SendButton.BackgroundColor = [0 0 1];
            app.SendButton.FontSize = 14;
            app.SendButton.FontWeight = 'bold';
            app.SendButton.FontColor = [1 1 1];
            app.SendButton.Position = [44 187 100 25];
            app.SendButton.Text = 'SEND';

            % Create FeedbackTextAreaLabel
            app.FeedbackTextAreaLabel = uilabel(app.COMMUNICATIONTab);
            app.FeedbackTextAreaLabel.BackgroundColor = [0 1 1];
            app.FeedbackTextAreaLabel.HorizontalAlignment = 'center';
            app.FeedbackTextAreaLabel.FontSize = 14;
            app.FeedbackTextAreaLabel.FontWeight = 'bold';
            app.FeedbackTextAreaLabel.Position = [334 627 70 22];
            app.FeedbackTextAreaLabel.Text = 'Feedback';

            % Create FeedbackTextArea
            app.FeedbackTextArea = uitextarea(app.COMMUNICATIONTab);
            app.FeedbackTextArea.FontSize = 14;
            app.FeedbackTextArea.FontWeight = 'bold';
            app.FeedbackTextArea.BackgroundColor = [0.9412 0.9412 0.9412];
            app.FeedbackTextArea.Position = [412 494 319 157];

            % Create DataPreviewLabel
            app.DataPreviewLabel = uilabel(app.COMMUNICATIONTab);
            app.DataPreviewLabel.BackgroundColor = [0.4235 0.9569 1];
            app.DataPreviewLabel.HorizontalAlignment = 'center';
            app.DataPreviewLabel.FontSize = 14;
            app.DataPreviewLabel.FontWeight = 'bold';
            app.DataPreviewLabel.Position = [334 316 58 34];
            app.DataPreviewLabel.Text = {'Data '; 'Preview'};

            % Create PacketTextArea
            app.PacketTextArea = uitextarea(app.COMMUNICATIONTab);
            app.PacketTextArea.FontSize = 14;
            app.PacketTextArea.FontWeight = 'bold';
            app.PacketTextArea.BackgroundColor = [0.9412 0.9412 0.9412];
            app.PacketTextArea.Position = [401 251 330 163];

            % Create StopRobotButton
            app.StopRobotButton = uibutton(app.COMMUNICATIONTab, 'push');
            app.StopRobotButton.ButtonPushedFcn = createCallbackFcn(app, @StopRobotButtonPushed, true);
            app.StopRobotButton.BackgroundColor = [1 0 0];
            app.StopRobotButton.FontSize = 14;
            app.StopRobotButton.FontWeight = 'bold';
            app.StopRobotButton.FontColor = [1 1 1];
            app.StopRobotButton.Position = [156 186 107 25];
            app.StopRobotButton.Text = 'STOP ROBOT';

            % Create MANUALCONTROLJOGTab
            app.MANUALCONTROLJOGTab = uitab(app.TabGroup);
            app.MANUALCONTROLJOGTab.Title = 'MANUAL CONTROL(JOG)';
            app.MANUALCONTROLJOGTab.ForegroundColor = [0 0 1];

            % Create JogPanel
            app.JogPanel = uipanel(app.MANUALCONTROLJOGTab);
            app.JogPanel.Title = 'JOG CONTROL';
            app.JogPanel.Position = [25 146 345 505];

            % Create MODELabel
            app.MODELabel = uilabel(app.JogPanel);
            app.MODELabel.BackgroundColor = [0.902 0.902 0.902];
            app.MODELabel.HorizontalAlignment = 'center';
            app.MODELabel.FontSize = 13;
            app.MODELabel.FontWeight = 'bold';
            app.MODELabel.FontColor = [0 0 1];
            app.MODELabel.Position = [20 406 100 22];
            app.MODELabel.Text = 'JOG CONTROL';

            % Create JogModeSwitch
            app.JogModeSwitch = uiswitch(app.JogPanel, 'slider');
            app.JogModeSwitch.Items = {'XYZ', 'JOINT'};
            app.JogModeSwitch.ValueChangedFcn = createCallbackFcn(app, @JogModeSwitchValueChanged, true);
            app.JogModeSwitch.FontSize = 13;
            app.JogModeSwitch.FontWeight = 'bold';
            app.JogModeSwitch.FontColor = [0.8196 0.0157 0.5451];
            app.JogModeSwitch.Position = [46 441 30 13];
            app.JogModeSwitch.Value = 'XYZ';

            % Create mmXYZdegJOINTLabel
            app.mmXYZdegJOINTLabel = uilabel(app.JogPanel);
            app.mmXYZdegJOINTLabel.HorizontalAlignment = 'center';
            app.mmXYZdegJOINTLabel.FontSize = 14;
            app.mmXYZdegJOINTLabel.FontWeight = 'bold';
            app.mmXYZdegJOINTLabel.Position = [40 360 58 22];
            app.mmXYZdegJOINTLabel.Text = 'Velocity';

            % Create JogStepEditField
            app.JogStepEditField = uieditfield(app.JogPanel, 'numeric');
            app.JogStepEditField.ValueChangedFcn = createCallbackFcn(app, @JogStepEditFieldValueChanged, true);
            app.JogStepEditField.HorizontalAlignment = 'center';
            app.JogStepEditField.FontSize = 14;
            app.JogStepEditField.FontWeight = 'bold';
            app.JogStepEditField.Position = [136 357 64 22];
            app.JogStepEditField.Value = 1;

            % Create XYZLabel
            app.XYZLabel = uilabel(app.JogPanel);
            app.XYZLabel.BackgroundColor = [1 1 1];
            app.XYZLabel.HorizontalAlignment = 'center';
            app.XYZLabel.FontSize = 14;
            app.XYZLabel.FontWeight = 'bold';
            app.XYZLabel.FontColor = [1 0 0];
            app.XYZLabel.Position = [29 303 283 31];
            app.XYZLabel.Text = 'XYZ';

            % Create JOINTLabel
            app.JOINTLabel = uilabel(app.JogPanel);
            app.JOINTLabel.BackgroundColor = [1 1 1];
            app.JOINTLabel.HorizontalAlignment = 'center';
            app.JOINTLabel.FontSize = 14;
            app.JOINTLabel.FontWeight = 'bold';
            app.JOINTLabel.FontColor = [1 0 0];
            app.JOINTLabel.Position = [29 143 285 31];
            app.JOINTLabel.Text = 'JOINT';

            % Create JogHomeButton
            app.JogHomeButton = uibutton(app.JogPanel, 'push');
            app.JogHomeButton.ButtonPushedFcn = createCallbackFcn(app, @JogHomeButtonPushed, true);
            app.JogHomeButton.BackgroundColor = [0 1 0];
            app.JogHomeButton.FontSize = 14;
            app.JogHomeButton.FontWeight = 'bold';
            app.JogHomeButton.Position = [227 434 100 25];
            app.JogHomeButton.Text = 'HOME';

            % Create JogStopButton
            app.JogStopButton = uibutton(app.JogPanel, 'push');
            app.JogStopButton.ButtonPushedFcn = createCallbackFcn(app, @JogStopButtonPushed, true);
            app.JogStopButton.BackgroundColor = [1 1 1];
            app.JogStopButton.FontSize = 14;
            app.JogStopButton.FontWeight = 'bold';
            app.JogStopButton.FontColor = [1 0 0];
            app.JogStopButton.Position = [227 397 100 25];
            app.JogStopButton.Text = 'STOP';

            % Create XPlusButton
            app.XPlusButton = uibutton(app.JogPanel, 'state');
            app.XPlusButton.ValueChangedFcn = createCallbackFcn(app, @XPlusButtonValueChanged, true);
            app.XPlusButton.Text = '- X';
            app.XPlusButton.BackgroundColor = [1 1 0];
            app.XPlusButton.FontSize = 14;
            app.XPlusButton.FontWeight = 'bold';
            app.XPlusButton.FontColor = [0 0 1];
            app.XPlusButton.Position = [29 189 80 40];

            % Create YPlusButton
            app.YPlusButton = uibutton(app.JogPanel, 'state');
            app.YPlusButton.ValueChangedFcn = createCallbackFcn(app, @YPlusButtonValueChanged, true);
            app.YPlusButton.Text = '+ Y';
            app.YPlusButton.BackgroundColor = [0 1 1];
            app.YPlusButton.FontSize = 14;
            app.YPlusButton.FontWeight = 'bold';
            app.YPlusButton.FontColor = [0 0 1];
            app.YPlusButton.Position = [127 247 80 40];

            % Create ZPlusButton
            app.ZPlusButton = uibutton(app.JogPanel, 'state');
            app.ZPlusButton.ValueChangedFcn = createCallbackFcn(app, @ZPlusButtonValueChanged, true);
            app.ZPlusButton.Text = '+ Z';
            app.ZPlusButton.BackgroundColor = [0 1 1];
            app.ZPlusButton.FontSize = 14;
            app.ZPlusButton.FontWeight = 'bold';
            app.ZPlusButton.FontColor = [0 0 1];
            app.ZPlusButton.Position = [229 247 80 40];

            % Create XMinusButton
            app.XMinusButton = uibutton(app.JogPanel, 'state');
            app.XMinusButton.ValueChangedFcn = createCallbackFcn(app, @XMinusButtonValueChanged, true);
            app.XMinusButton.Text = '+ X';
            app.XMinusButton.BackgroundColor = [0 1 1];
            app.XMinusButton.FontSize = 14;
            app.XMinusButton.FontWeight = 'bold';
            app.XMinusButton.FontColor = [0 0 1];
            app.XMinusButton.Position = [29 247 80 40];

            % Create YMinusButton
            app.YMinusButton = uibutton(app.JogPanel, 'state');
            app.YMinusButton.ValueChangedFcn = createCallbackFcn(app, @YMinusButtonValueChanged, true);
            app.YMinusButton.Text = '- Y';
            app.YMinusButton.BackgroundColor = [1 1 0];
            app.YMinusButton.FontSize = 14;
            app.YMinusButton.FontWeight = 'bold';
            app.YMinusButton.FontColor = [0 0 0];
            app.YMinusButton.Position = [127 189 80 40];

            % Create ZMinusButton
            app.ZMinusButton = uibutton(app.JogPanel, 'state');
            app.ZMinusButton.ValueChangedFcn = createCallbackFcn(app, @ZMinusButtonValueChanged, true);
            app.ZMinusButton.Text = '- Z';
            app.ZMinusButton.BackgroundColor = [1 1 0];
            app.ZMinusButton.FontSize = 14;
            app.ZMinusButton.FontWeight = 'bold';
            app.ZMinusButton.FontColor = [0 0 0];
            app.ZMinusButton.Position = [229 189 80 40];

            % Create Theta1PlusButton
            app.Theta1PlusButton = uibutton(app.JogPanel, 'state');
            app.Theta1PlusButton.ValueChangedFcn = createCallbackFcn(app, @Theta1PlusButtonValueChanged, true);
            app.Theta1PlusButton.Text = '+ T1';
            app.Theta1PlusButton.BackgroundColor = [0 1 1];
            app.Theta1PlusButton.FontSize = 14;
            app.Theta1PlusButton.FontWeight = 'bold';
            app.Theta1PlusButton.FontColor = [0 0 1];
            app.Theta1PlusButton.Position = [29 78 80 40];

            % Create Theta2PlusButton
            app.Theta2PlusButton = uibutton(app.JogPanel, 'state');
            app.Theta2PlusButton.ValueChangedFcn = createCallbackFcn(app, @Theta2PlusButtonValueChanged, true);
            app.Theta2PlusButton.Text = '+ T2';
            app.Theta2PlusButton.BackgroundColor = [0 1 1];
            app.Theta2PlusButton.FontSize = 14;
            app.Theta2PlusButton.FontWeight = 'bold';
            app.Theta2PlusButton.FontColor = [0 0 1];
            app.Theta2PlusButton.Position = [127 78 80 40];

            % Create Theta3PlusButton
            app.Theta3PlusButton = uibutton(app.JogPanel, 'state');
            app.Theta3PlusButton.ValueChangedFcn = createCallbackFcn(app, @Theta3PlusButtonValueChanged, true);
            app.Theta3PlusButton.Text = '+ T3';
            app.Theta3PlusButton.BackgroundColor = [0 1 1];
            app.Theta3PlusButton.FontSize = 14;
            app.Theta3PlusButton.FontWeight = 'bold';
            app.Theta3PlusButton.FontColor = [0 0 1];
            app.Theta3PlusButton.Position = [229 78 80 40];

            % Create Theta1MinusButton
            app.Theta1MinusButton = uibutton(app.JogPanel, 'state');
            app.Theta1MinusButton.ValueChangedFcn = createCallbackFcn(app, @Theta1MinusButtonValueChanged, true);
            app.Theta1MinusButton.Text = '- T1';
            app.Theta1MinusButton.BackgroundColor = [1 1 0];
            app.Theta1MinusButton.FontSize = 14;
            app.Theta1MinusButton.FontWeight = 'bold';
            app.Theta1MinusButton.FontColor = [0 0 0];
            app.Theta1MinusButton.Position = [29 20 80 40];

            % Create Theta2MinusButton
            app.Theta2MinusButton = uibutton(app.JogPanel, 'state');
            app.Theta2MinusButton.ValueChangedFcn = createCallbackFcn(app, @Theta2MinusButtonValueChanged, true);
            app.Theta2MinusButton.Text = '- T2';
            app.Theta2MinusButton.BackgroundColor = [1 1 0];
            app.Theta2MinusButton.FontSize = 14;
            app.Theta2MinusButton.FontWeight = 'bold';
            app.Theta2MinusButton.FontColor = [0 0 0];
            app.Theta2MinusButton.Position = [127 20 80 40];

            % Create Theta3MinusButton
            app.Theta3MinusButton = uibutton(app.JogPanel, 'state');
            app.Theta3MinusButton.ValueChangedFcn = createCallbackFcn(app, @Theta3MinusButtonValueChanged, true);
            app.Theta3MinusButton.Text = '- T3';
            app.Theta3MinusButton.BackgroundColor = [1 1 0];
            app.Theta3MinusButton.FontSize = 14;
            app.Theta3MinusButton.FontWeight = 'bold';
            app.Theta3MinusButton.FontColor = [0 0 0];
            app.Theta3MinusButton.Position = [229 20 80 40];

            % Create JOGSwitchLabel
            app.JOGSwitchLabel = uilabel(app.JogPanel);
            app.JOGSwitchLabel.BackgroundColor = [0.902 0.902 0.902];
            app.JOGSwitchLabel.HorizontalAlignment = 'center';
            app.JOGSwitchLabel.FontSize = 13;
            app.JOGSwitchLabel.FontWeight = 'bold';
            app.JOGSwitchLabel.FontColor = [0 0 1];
            app.JOGSwitchLabel.Position = [153 404 32 22];
            app.JOGSwitchLabel.Text = 'JOG';

            % Create JogSwitch
            app.JogSwitch = uiswitch(app.JogPanel, 'slider');
            app.JogSwitch.ValueChangedFcn = createCallbackFcn(app, @JogSwitchValueChanged, true);
            app.JogSwitch.FontSize = 13;
            app.JogSwitch.FontWeight = 'bold';
            app.JogSwitch.FontColor = [0.8196 0.0157 0.5451];
            app.JogSwitch.Position = [156 441 30 14];

            % Create CurrentPositionPanel
            app.CurrentPositionPanel = uipanel(app.MANUALCONTROLJOGTab);
            app.CurrentPositionPanel.Title = 'Current Position';
            app.CurrentPositionPanel.Position = [401 145 338 503];

            % Create CartesianLabel
            app.CartesianLabel = uilabel(app.CurrentPositionPanel);
            app.CartesianLabel.BackgroundColor = [0 0 1];
            app.CartesianLabel.HorizontalAlignment = 'center';
            app.CartesianLabel.FontSize = 14;
            app.CartesianLabel.FontColor = [1 1 1];
            app.CartesianLabel.Position = [28 406 80 40];
            app.CartesianLabel.Text = 'Cartesian';

            % Create XLabel
            app.XLabel = uilabel(app.CurrentPositionPanel);
            app.XLabel.FontSize = 14;
            app.XLabel.Position = [81 354 25 22];
            app.XLabel.Text = 'X :';

            % Create YLabel
            app.YLabel = uilabel(app.CurrentPositionPanel);
            app.YLabel.FontSize = 14;
            app.YLabel.Position = [81 313 25 22];
            app.YLabel.Text = 'Y :';

            % Create ZLabel
            app.ZLabel = uilabel(app.CurrentPositionPanel);
            app.ZLabel.FontSize = 14;
            app.ZLabel.Position = [81 270 25 22];
            app.ZLabel.Text = 'Z :';

            % Create CurrentXEditField
            app.CurrentXEditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentXEditField.Editable = 'off';
            app.CurrentXEditField.HorizontalAlignment = 'center';
            app.CurrentXEditField.Position = [119 354 100 22];

            % Create CurrentYEditField
            app.CurrentYEditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentYEditField.Editable = 'off';
            app.CurrentYEditField.HorizontalAlignment = 'center';
            app.CurrentYEditField.Position = [119 313 100 22];

            % Create CurrentZEditField
            app.CurrentZEditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentZEditField.Editable = 'off';
            app.CurrentZEditField.HorizontalAlignment = 'center';
            app.CurrentZEditField.Position = [119 270 100 22];

            % Create JointLabel
            app.JointLabel = uilabel(app.CurrentPositionPanel);
            app.JointLabel.BackgroundColor = [0 0 1];
            app.JointLabel.HorizontalAlignment = 'center';
            app.JointLabel.FontSize = 14;
            app.JointLabel.FontColor = [1 1 1];
            app.JointLabel.Position = [28 191 80 40];
            app.JointLabel.Text = 'Joint';

            % Create Theta1Label
            app.Theta1Label = uilabel(app.CurrentPositionPanel);
            app.Theta1Label.FontSize = 14;
            app.Theta1Label.Position = [81 126 28 22];
            app.Theta1Label.Text = 'T1 :';

            % Create Theta2Label
            app.Theta2Label = uilabel(app.CurrentPositionPanel);
            app.Theta2Label.FontSize = 14;
            app.Theta2Label.Position = [81 85 28 22];
            app.Theta2Label.Text = 'T2 :';

            % Create Theta3Label
            app.Theta3Label = uilabel(app.CurrentPositionPanel);
            app.Theta3Label.FontSize = 14;
            app.Theta3Label.Position = [81 42 28 22];
            app.Theta3Label.Text = 'T3 :';

            % Create CurrentTheta1EditField
            app.CurrentTheta1EditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentTheta1EditField.Editable = 'off';
            app.CurrentTheta1EditField.HorizontalAlignment = 'center';
            app.CurrentTheta1EditField.Position = [119 126 100 22];

            % Create CurrentTheta2EditField
            app.CurrentTheta2EditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentTheta2EditField.Editable = 'off';
            app.CurrentTheta2EditField.HorizontalAlignment = 'center';
            app.CurrentTheta2EditField.Position = [119 85 100 22];

            % Create CurrentTheta3EditField
            app.CurrentTheta3EditField = uieditfield(app.CurrentPositionPanel, 'numeric');
            app.CurrentTheta3EditField.Editable = 'off';
            app.CurrentTheta3EditField.HorizontalAlignment = 'center';
            app.CurrentTheta3EditField.Position = [119 42 100 22];

            % Create mmLabel
            app.mmLabel = uilabel(app.CurrentPositionPanel);
            app.mmLabel.FontSize = 14;
            app.mmLabel.Position = [233 356 38 22];
            app.mmLabel.Text = '(mm)';

            % Create mmLabel_2
            app.mmLabel_2 = uilabel(app.CurrentPositionPanel);
            app.mmLabel_2.FontSize = 14;
            app.mmLabel_2.Position = [233 313 38 22];
            app.mmLabel_2.Text = '(mm)';

            % Create mmLabel_3
            app.mmLabel_3 = uilabel(app.CurrentPositionPanel);
            app.mmLabel_3.FontSize = 14;
            app.mmLabel_3.Position = [233 270 38 22];
            app.mmLabel_3.Text = '(mm)';

            % Create degLabel_7
            app.degLabel_7 = uilabel(app.CurrentPositionPanel);
            app.degLabel_7.FontSize = 14;
            app.degLabel_7.Position = [233 126 38 22];
            app.degLabel_7.Text = '(deg)';

            % Create degLabel_8
            app.degLabel_8 = uilabel(app.CurrentPositionPanel);
            app.degLabel_8.FontSize = 14;
            app.degLabel_8.Position = [233 85 38 22];
            app.degLabel_8.Text = '(deg)';

            % Create degLabel_9
            app.degLabel_9 = uilabel(app.CurrentPositionPanel);
            app.degLabel_9.FontSize = 14;
            app.degLabel_9.Position = [233 40 38 22];
            app.degLabel_9.Text = '(deg)';

            % Show the figure after all components are created
            app.DeltaRobotSimulationUIFigure.Visible = 'on';
        end
    end

    % App creation and deletion
    methods (Access = public)

        % Construct app
        function app = DeltaRobotGUI

            % Create UIFigure and components
            createComponents(app)

            % Register the app with App Designer
            registerApp(app, app.DeltaRobotSimulationUIFigure)

            % Execute the startup function
            runStartupFcn(app, @startupFcn)

            if nargout == 0
                clear app
            end
        end

        % Code that executes before app deletion
        function delete(app)
            try
                CloseApp(app);
            catch
            end
            try
                delete(app.DeltaRobotSimulationUIFigure);
            catch
            end
        end
    end
end