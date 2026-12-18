function AUTO_CSV_LOGGER(action)
% AUTO_CSV_LOGGER
% Automatically start/stop the Direct ROS CSV Logger with Simulink Run/Stop.
%
% Simulink StartFcn:
%   AUTO_CSV_LOGGER('start');
%
% Simulink StopFcn:
%   AUTO_CSV_LOGGER('stop');

if nargin < 1
    action = 'start';
end

switch lower(action)

    case 'start'

        fprintf('\n====================================\n');
        fprintf(' AUTO CSV LOGGER - START\n');
        fprintf('====================================\n');

        try
            % If an old logger is still active, stop it first
            active = evalin('base', ...
                'exist(''AI_ROS_CSV_DIRECT_ACTIVE'',''var'') && AI_ROS_CSV_DIRECT_ACTIVE');

            if active
                delta_system_sync_setup('stopcsv');
                pause(0.1);
            end
        catch
        end

        % Start the Direct ROS logger
        delta_system_sync_setup;

        fprintf('CSV logging source : ROS_DIRECT\n');
        fprintf('Logger             : ACTIVE\n');
        fprintf('====================================\n\n');


    case 'stop'

        fprintf('\n====================================\n');
        fprintf(' AUTO CSV LOGGER - STOP\n');
        fprintf('====================================\n');

        try
            % Print the final status before stopping
            delta_system_sync_setup('status');
        catch
        end

        try
            % Stop the CSV subscriber
            delta_system_sync_setup('stopcsv');
        catch ME
            warning('AUTO_CSV_LOGGER:StopError', ...
                'Cannot stop CSV logger: %s', ME.message);
        end

        fprintf('Logger             : STOPPED\n');
        fprintf('====================================\n\n');


    otherwise

        error('AUTO_CSV_LOGGER:BadAction', ...
            'Use AUTO_CSV_LOGGER(''start'') or AUTO_CSV_LOGGER(''stop'').');
end

end