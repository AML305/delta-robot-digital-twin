classdef DeltaRobotRT < handle
    % DeltaRobotRT
    % Realtime Digital Twin receiver for Delta robot.
    %
    % Authoritative clock: STM32 timestamp_us
    % ROS2 topic: /delta/digital_twin_state
    % Data state update: every ROS frame (~100 Hz)
    % Graphics render: independent timer (default 30 Hz)
    %
    % Robot parameters are taken from the uploaded Simulink model:
    % Wb = 94 mm, Up = 37.5 mm, L = 180.28 mm, l = 382 mm, h = 32 mm.

    properties
        Node
        Subscriber
        RenderTimer

        Figure
        Axes

        BaseLine
        UpperLine = gobjects(3,1)
        LowerLine = gobjects(3,1)
        PlatformLine
        CenterPoint

        RenderHz = 30
        BufferCapacity = 60000

        LatestState = struct()
        LatestGeometry = struct()

        FrameCount = 0
        SourceGapCount = 0
        DuplicateCount = 0
        BackwardCount = 0
        MaxSourceDtMs = 0

        FirstTimestampUs = uint64(0)
        LastTimestampUs = uint64(0)
        HostTic = []
        LastHostElapsed = 0
        LagDriftMs = 0

        Buffer
        BufferWriteIndex = 0
        BufferWrapped = false

        Running = false
    end

    properties (Constant)
        Wb = 94.0
        Up = 37.5
        L  = 180.28
        l  = 382.0
        h  = 32.0
    end

    methods
        function obj = DeltaRobotRT(varargin)
            p = inputParser;
            addParameter(p,'RenderHz',30,@(x)isnumeric(x) && isscalar(x) && x>0);
            addParameter(p,'BufferCapacity',60000,@(x)isnumeric(x) && isscalar(x) && x>=1000);
            parse(p,varargin{:});

            obj.RenderHz = double(p.Results.RenderHz);
            obj.BufferCapacity = round(double(p.Results.BufferCapacity));

            % Columns:
            % 1 timestamp_us
            % 2:4 q_actual_rad
            % 5:7 q_cmd_rad
            % 8 move_id
            % 9 cycle_id
            % 10 motion_active
            % 11 source_dt_ms
            % 12 lag_drift_ms
            obj.Buffer = nan(obj.BufferCapacity,12);

            obj.createFigure();

            obj.Node = ros2node("/matlab_delta_rt");

            callback = @(varargin)obj.onRosMessage(varargin{:});

            obj.Subscriber = ros2subscriber( ...
                obj.Node, ...
                "/delta/digital_twin_state", ...
                "delta_msgs/DigitalTwinState", ...
                callback, ...
                "History","keeplast", ...
                "Depth",1000, ...
                "Reliability","reliable", ...
                "Durability","volatile");

            obj.RenderTimer = timer( ...
                'ExecutionMode','fixedSpacing', ...
                'Period',1/obj.RenderHz, ...
                'BusyMode','drop', ...
                'TimerFcn',@(~,~)obj.renderLatest());

            start(obj.RenderTimer);
            obj.Running = true;

            fprintf('\nDELTA ROBOT RT STARTED\n');
            fprintf('Topic        : /delta/digital_twin_state\n');
            fprintf('QoS          : Reliable / KeepLast / Depth 1000\n');
            fprintf('State rate   : source ~100 Hz\n');
            fprintf('Render rate  : %.1f Hz\n',obj.RenderHz);
            fprintf('Clock        : STM32 timestamp_us\n\n');
        end

        function delete(obj)
            obj.stop();
        end

        function stop(obj)
            if ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer)
                try
                    stop(obj.RenderTimer);
                catch
                end
                try
                    delete(obj.RenderTimer);
                catch
                end
            end

            obj.RenderTimer = [];

            % Releasing the subscriber/node stops MATLAB ROS callbacks.
            obj.Subscriber = [];
            obj.Node = [];

            obj.Running = false;
        end

        function onRosMessage(obj,varargin)
            % Compatible with callback signatures that pass msg only
            % or source + msg.
            if isempty(varargin)
                return
            end

            msg = varargin{end};

            try
                ts = uint64(msg.timestamp_us);

                qa = [ ...
                    double(msg.joint_angle_1_rad), ...
                    double(msg.joint_angle_2_rad), ...
                    double(msg.joint_angle_3_rad)];

                qc = [ ...
                    double(msg.q1_cmd_rad), ...
                    double(msg.q2_cmd_rad), ...
                    double(msg.q3_cmd_rad)];

                moveId = double(msg.move_id);
                cycleId = double(msg.cycle_id);
                motionActive = double(msg.motion_active);

                sourceDtMs = NaN;

                if obj.FrameCount == 0
                    obj.FirstTimestampUs = ts;
                    obj.LastTimestampUs = ts;
                    obj.HostTic = tic;
                    obj.LastHostElapsed = 0;
                    obj.LagDriftMs = 0;
                else
                    dUs = double(ts) - double(obj.LastTimestampUs);
                    sourceDtMs = dUs/1000.0;

                    if dUs == 0
                        obj.DuplicateCount = obj.DuplicateCount + 1;
                    elseif dUs < 0
                        obj.BackwardCount = obj.BackwardCount + 1;
                    else
                        obj.MaxSourceDtMs = max(obj.MaxSourceDtMs,sourceDtMs);
                        if sourceDtMs > 20.0
                            obj.SourceGapCount = obj.SourceGapCount + 1;
                        end
                    end

                    obj.LastTimestampUs = ts;

                    sourceElapsed = (double(ts)-double(obj.FirstTimestampUs))*1e-6;
                    hostElapsed = toc(obj.HostTic);

                    % Relative drift only. It does not require synchronized
                    % absolute clocks between STM32 and PC.
                    obj.LagDriftMs = (hostElapsed-sourceElapsed)*1000.0;
                    obj.LastHostElapsed = hostElapsed;
                end

                [geom,valid] = obj.forwardGeometry(qa);

                obj.FrameCount = obj.FrameCount + 1;

                st.timestamp_us = ts;
                st.q_actual_rad = qa;
                st.q_cmd_rad = qc;
                st.move_id = moveId;
                st.cycle_id = cycleId;
                st.motion_active = motionActive;
                st.source_dt_ms = sourceDtMs;
                st.lag_drift_ms = obj.LagDriftMs;
                st.valid_fk = valid;

                obj.LatestState = st;

                if valid
                    obj.LatestGeometry = geom;
                end

                obj.pushBuffer( ...
                    double(ts),qa,qc,moveId,cycleId,motionActive, ...
                    sourceDtMs,obj.LagDriftMs);

            catch ME
                warning('DeltaRobotRT:Callback','ROS callback error: %s',ME.message);
            end
        end

        function [geom,valid] = forwardGeometry(obj,q)
            q1 = q(1);
            q2 = q(2);
            q3 = q(3);

            Wb = obj.Wb;
            Up = obj.Up;
            L  = obj.L;
            ll = obj.l;
            h  = obj.h;

            sqrt3 = sqrt(3);

            % Actual base motor pivots.
            B = [ ...
                0,               -Wb,      h;
                sqrt3/2*Wb,       Wb/2,    h;
               -sqrt3/2*Wb,       Wb/2,    h];

            % Actual elbow points.
            E = [ ...
                0, -Wb-L*cos(q1), h+L*sin(q1);
                sqrt3/2*(Wb+L*cos(q2)), 0.5*(Wb+L*cos(q2)), h+L*sin(q2);
               -sqrt3/2*(Wb+L*cos(q3)), 0.5*(Wb+L*cos(q3)), h+L*sin(q3)];

            % Shifted sphere centers used by the exact FK implementation
            % already present in the user's Simulink model.
            x1 = 0;
            y1 = -Wb - L*cos(q1) + Up;
            z1 = h + L*sin(q1);

            Sp = sqrt3*Up;
            Wp = Up/2;

            x2 = sqrt3/2*(Wb + L*cos(q2)) - Sp/2;
            y2 = 0.5*(Wb + L*cos(q2)) - Wp;
            z2 = h + L*sin(q2);

            x3 = -sqrt3/2*(Wb + L*cos(q3)) + Sp/2;
            y3 = 0.5*(Wb + L*cos(q3)) - Wp;
            z3 = h + L*sin(q3);

            a1 = 2*(x1-x2);
            b1 = 2*(y1-y2);
            c1 = 2*(z1-z2);

            a2 = 2*(x1-x3);
            b2 = 2*(y1-y3);
            c2 = 2*(z1-z3);

            d1 = (x1^2+y1^2+z1^2) - (x2^2+y2^2+z2^2);
            d2 = (x1^2+y1^2+z1^2) - (x3^2+y3^2+z3^2);

            Delta = a1*b2-a2*b1;

            valid = false;
            geom = struct();

            if abs(Delta) < 1e-12
                return
            end

            f1 = (d1*b2-d2*b1)/Delta;
            f2 = -(c1*b2-c2*b1)/Delta;

            f3 = (a1*d2-a2*d1)/Delta;
            f4 = -(a1*c2-a2*c1)/Delta;

            Aq = f2^2+f4^2+1;

            Bq = 2*f2*(f1-x1) + 2*f4*(f3-y1) - 2*z1;
            Cq = (f1-x1)^2 + (f3-y1)^2 + z1^2 - ll^2;

            delta_q = Bq^2-4*Aq*Cq;

            if delta_q < 0
                return
            end

            zsol1 = (-Bq+sqrt(delta_q))/(2*Aq);
            zsol2 = (-Bq-sqrt(delta_q))/(2*Aq);

            if zsol1 < 0 && zsol2 < 0
                Z = min(zsol1,zsol2);
            elseif zsol1 < 0
                Z = zsol1;
            else
                Z = zsol2;
            end

            X = f1+f2*Z;
            Y = f3+f4*Z;

            C = [X,Y,Z];

            % Actual platform attachment points.
            P = [ ...
                X,              Y-Up,    Z;
                X+sqrt3*Up/2,   Y+Up/2,  Z;
                X-sqrt3*Up/2,   Y+Up/2,  Z];

            geom.B = B;
            geom.E = E;
            geom.P = P;
            geom.C = C;

            valid = true;
        end

        function createFigure(obj)
            obj.Figure = figure( ...
                'Name','DeltaRobot_RT - STM32 synchronized', ...
                'NumberTitle','off');

            obj.Axes = axes(obj.Figure);
            hold(obj.Axes,'on');
            grid(obj.Axes,'on');
            axis(obj.Axes,'equal');

            xlabel(obj.Axes,'X [mm]');
            ylabel(obj.Axes,'Y [mm]');
            zlabel(obj.Axes,'Z [mm]');

            xlim(obj.Axes,[-500 500]);
            ylim(obj.Axes,[-500 500]);
            zlim(obj.Axes,[-550 150]);

            view(obj.Axes,3);

            nan3 = [NaN NaN NaN];

            obj.BaseLine = plot3(obj.Axes,nan3,nan3,nan3,'LineWidth',2);

            for i = 1:3
                obj.UpperLine(i) = plot3(obj.Axes,nan(1,2),nan(1,2),nan(1,2),'LineWidth',3);
                obj.LowerLine(i) = plot3(obj.Axes,nan(1,2),nan(1,2),nan(1,2),'LineWidth',2);
            end

            obj.PlatformLine = plot3(obj.Axes,nan3,nan3,nan3,'LineWidth',3);
            obj.CenterPoint = plot3(obj.Axes,NaN,NaN,NaN,'o','MarkerSize',7,'LineWidth',2);

            title(obj.Axes,'Waiting for /delta/digital_twin_state ...');
        end

        function renderLatest(obj)
            if ~obj.Running || isempty(obj.Figure) || ~isvalid(obj.Figure)
                return
            end

            if isempty(fieldnames(obj.LatestGeometry))
                return
            end

            g = obj.LatestGeometry;
            B = g.B;
            E = g.E;
            P = g.P;
            C = g.C;

            baseClosed = [B;B(1,:)];
            set(obj.BaseLine, ...
                'XData',baseClosed(:,1), ...
                'YData',baseClosed(:,2), ...
                'ZData',baseClosed(:,3));

            for i = 1:3
                set(obj.UpperLine(i), ...
                    'XData',[B(i,1) E(i,1)], ...
                    'YData',[B(i,2) E(i,2)], ...
                    'ZData',[B(i,3) E(i,3)]);

                set(obj.LowerLine(i), ...
                    'XData',[E(i,1) P(i,1)], ...
                    'YData',[E(i,2) P(i,2)], ...
                    'ZData',[E(i,3) P(i,3)]);
            end

            platformClosed = [P;P(1,:)];
            set(obj.PlatformLine, ...
                'XData',platformClosed(:,1), ...
                'YData',platformClosed(:,2), ...
                'ZData',platformClosed(:,3));

            set(obj.CenterPoint, ...
                'XData',C(1), ...
                'YData',C(2), ...
                'ZData',C(3));

            if ~isempty(fieldnames(obj.LatestState))
                s = obj.LatestState;
                title(obj.Axes,sprintf( ...
                    ['DeltaRobot\\_RT | frames=%d | move=%d | cycle=%d | ' ...
                     'src max=%.3f ms | gaps=%d | drift=%+.1f ms'], ...
                    obj.FrameCount, ...
                    round(s.move_id), ...
                    round(s.cycle_id), ...
                    obj.MaxSourceDtMs, ...
                    obj.SourceGapCount, ...
                    obj.LagDriftMs));
            end

            drawnow limitrate nocallbacks
        end

        function pushBuffer(obj,ts,qa,qc,moveId,cycleId,motionActive,sourceDtMs,lagMs)
            obj.BufferWriteIndex = obj.BufferWriteIndex + 1;

            if obj.BufferWriteIndex > obj.BufferCapacity
                obj.BufferWriteIndex = 1;
                obj.BufferWrapped = true;
            end

            i = obj.BufferWriteIndex;

            obj.Buffer(i,:) = [ ...
                ts, ...
                qa(1),qa(2),qa(3), ...
                qc(1),qc(2),qc(3), ...
                moveId,cycleId,motionActive, ...
                sourceDtMs,lagMs];
        end

        function T = getLog(obj)
            if obj.BufferWriteIndex == 0
                T = table();
                return
            end

            if obj.BufferWrapped
                idx = [obj.BufferWriteIndex+1:obj.BufferCapacity, 1:obj.BufferWriteIndex];
            else
                idx = 1:obj.BufferWriteIndex;
            end

            A = obj.Buffer(idx,:);

            T = array2table(A,'VariableNames',{ ...
                'timestamp_us', ...
                'q1_actual_rad','q2_actual_rad','q3_actual_rad', ...
                'q1_cmd_rad','q2_cmd_rad','q3_cmd_rad', ...
                'move_id','cycle_id','motion_active', ...
                'source_dt_ms','lag_drift_ms'});
        end

        function saveCSV(obj,filename)
            if nargin < 2 || strlength(string(filename)) == 0
                filename = ['DeltaRobot_RT_' datestr(now,'yyyymmdd_HHMMSS') '.csv'];
            end

            T = obj.getLog();
            writetable(T,filename);
            fprintf('Saved: %s\n',filename);
        end

        function report(obj)
            fprintf('\n========== DELTA ROBOT RT ==========\n');
            fprintf('Frames             : %d\n',obj.FrameCount);
            fprintf('Max source dt      : %.3f ms\n',obj.MaxSourceDtMs);
            fprintf('Source gaps >20 ms : %d\n',obj.SourceGapCount);
            fprintf('Duplicate          : %d\n',obj.DuplicateCount);
            fprintf('Backward           : %d\n',obj.BackwardCount);
            fprintf('Lag drift          : %+.3f ms\n',obj.LagDriftMs);

            if ~isempty(fieldnames(obj.LatestState))
                s = obj.LatestState;
                fprintf('q actual [rad]     : [%.6f %.6f %.6f]\n',s.q_actual_rad);
                fprintf('q cmd [rad]        : [%.6f %.6f %.6f]\n',s.q_cmd_rad);
                fprintf('Move / Cycle       : %d / %d\n',round(s.move_id),round(s.cycle_id));
            end

            fprintf('====================================\n\n');
        end
    end
end
