%% Robot Delta synchronized PTP test
% 0 deg -> 2 deg -> hold -> 0 deg
%
% Run delta_system_sync_setup.m first.
% Start Simulink logging before section B.

%% A. Go to 0 deg
cmd = ros2message(pubAI);
cmd.command_id = uint32(100);
cmd.command_type = uint8(3);
cmd.apply_policy = uint8(0);
cmd.target_q1_rad = 0.0;
cmd.target_q2_rad = 0.0;
cmd.target_q3_rad = 0.0;
cmd.velocity_scale = 1.0;
cmd.acceleration_scale = 1.0;
cmd.jerk_scale = 1.0;
cmd.confidence = 1.0;
cmd.correction_enabled = false;
cmd.profile_enabled = false;
send(pubAI,cmd);

%% B. 0 -> 2 deg
cmd = ros2message(pubAI);
cmd.command_id = uint32(101);
cmd.command_type = uint8(3);
cmd.apply_policy = uint8(0);
cmd.target_q1_rad = deg2rad(2);
cmd.target_q2_rad = deg2rad(2);
cmd.target_q3_rad = deg2rad(2);
cmd.velocity_scale = 1.0;
cmd.acceleration_scale = 1.0;
cmd.jerk_scale = 1.0;
cmd.confidence = 1.0;
cmd.correction_enabled = false;
cmd.profile_enabled = false;
send(pubAI,cmd);

%% C. 2 -> 0 deg
cmd = ros2message(pubAI);
cmd.command_id = uint32(102);
cmd.command_type = uint8(3);
cmd.apply_policy = uint8(0);
cmd.target_q1_rad = 0.0;
cmd.target_q2_rad = 0.0;
cmd.target_q3_rad = 0.0;
cmd.velocity_scale = 1.0;
cmd.acceleration_scale = 1.0;
cmd.jerk_scale = 1.0;
cmd.confidence = 1.0;
cmd.correction_enabled = false;
cmd.profile_enabled = false;
send(pubAI,cmd);
