function traj = Delta_Reference_Trajectory(A, B, T, dt)
% ==============================================================
% DELTA ROBOT - REFERENCE TRAJECTORY GENERATOR
%
% Generates the theoretical trajectory from A -> B
%
% INPUT
%   A  = [X Y Z] start point (mm)
%   B  = [X Y Z] end point (mm)
%   T  = move time (s)
%   dt = sampling step (s)
%
% OUTPUT
%   traj.t
%
%   Cartesian:
%   traj.X
%   traj.Y
%   traj.Z
%   traj.Vx
%   traj.Vy
%   traj.Vz
%   traj.Ax
%   traj.Ay
%   traj.Az
%   traj.V
%   traj.A
%
%   Joint:
%   traj.theta1
%   traj.theta2
%   traj.theta3
%   traj.theta1_dot
%   traj.theta2_dot
%   traj.theta3_dot
%   traj.theta1_ddot
%   traj.theta2_ddot
%   traj.theta3_ddot
%
%   FK:
%   traj.X_FK
%   traj.Y_FK
%   traj.Z_FK
%
%   Error:
%   traj.error_X
%   traj.error_Y
%   traj.error_Z
%
% ==============================================================


%% =============================================================
% 1. INPUT CHECK
% =============================================================

if numel(A) ~= 3
    error('A must have the form [X Y Z].');
end

if numel(B) ~= 3
    error('B must have the form [X Y Z].');
end

if T <= 0
    error('T must be > 0.');
end

if dt <= 0
    error('dt must be > 0.');
end


A = A(:).';
B = B(:).';


%% =============================================================
% 2. BUILD THE TIME AXIS
% =============================================================

t = 0:dt:T;

% Make sure the last point lands exactly at T
if t(end) < T
    t = [t T];
end

N = numel(t);


%% =============================================================
% 3. PATH LENGTH A -> B
% =============================================================

Dx = B(1) - A(1);
Dy = B(2) - A(2);
Dz = B(3) - A(3);

Distance = sqrt(Dx^2 + Dy^2 + Dz^2);


%% =============================================================
% 4. QUINTIC TRAJECTORY FUNCTION
%
% s(tau) = 10tau^3 - 15tau^4 + 6tau^5
%
% ds/dt
% d2s/dt2
% =============================================================

tau = t / T;

% Position
s = 10*tau.^3 ...
    - 15*tau.^4 ...
    + 6*tau.^5;

% Velocity
sdot = (30*tau.^2 ...
       -60*tau.^3 ...
       +30*tau.^4) / T;

% Acceleration
sddot = (60*tau ...
        -180*tau.^2 ...
        +120*tau.^3) / T^2;


%% =============================================================
% 5. CARTESIAN TRAJECTORY
% =============================================================

X = A(1) + s*Dx;
Y = A(2) + s*Dy;
Z = A(3) + s*Dz;


%% =============================================================
% 6. CARTESIAN VELOCITY
% =============================================================

Vx = sdot*Dx;
Vy = sdot*Dy;
Vz = sdot*Dz;

% Velocity magnitude
V = sqrt(Vx.^2 + Vy.^2 + Vz.^2);


%% =============================================================
% 7. CARTESIAN ACCELERATION
% =============================================================

Ax = sddot*Dx;
Ay = sddot*Dy;
Az = sddot*Dz;

% Acceleration magnitude
Acc = sqrt(Ax.^2 + Ay.^2 + Az.^2);


%% =============================================================
% 8. INVERSE KINEMATICS
%
% X,Y,Z -> theta1,theta2,theta3
%
% Uses the robot's current IK directly
% =============================================================

theta1 = zeros(1,N);
theta2 = zeros(1,N);
theta3 = zeros(1,N);

for k = 1:N

    [theta1(k), theta2(k), theta3(k)] = ...
        Delta_Inverse_Kinematics(X(k), Y(k), Z(k));

    % Workspace check
    if isnan(theta1(k)) || ...
       isnan(theta2(k)) || ...
       isnan(theta3(k))

        error(['Invalid trajectory at t = %.4f s\n', ...
               'Position = [%.2f %.2f %.2f] mm'], ...
               t(k), X(k), Y(k), Z(k));
    end
end


%% =============================================================
% 9. JOINT VELOCITY
%
% Units:
% theta      : deg
% theta_dot  : deg/s
% =============================================================

theta1_dot = gradient(theta1, t);
theta2_dot = gradient(theta2, t);
theta3_dot = gradient(theta3, t);


%% =============================================================
% 10. JOINT ACCELERATION
%
% Units:
% theta_ddot : deg/s^2
% =============================================================

theta1_ddot = gradient(theta1_dot, t);
theta2_ddot = gradient(theta2_dot, t);
theta3_ddot = gradient(theta3_dot, t);


%% =============================================================
% 11. RE-CHECK WITH FK
%
% theta1 theta2 theta3 -> X_FK Y_FK Z_FK
% =============================================================

X_FK = zeros(1,N);
Y_FK = zeros(1,N);
Z_FK = zeros(1,N);

for k = 1:N

    [X_FK(k), Y_FK(k), Z_FK(k)] = ...
        Delta_Forward_Kinematics( ...
        theta1(k), ...
        theta2(k), ...
        theta3(k));

end


%% =============================================================
% 12. IK -> FK ERROR
% =============================================================

error_X = X_FK - X;
error_Y = Y_FK - Y;
error_Z = Z_FK - Z;


%% =============================================================
% 13. STORE RESULTS
% =============================================================

traj.t = t;

% Cartesian
traj.X = X;
traj.Y = Y;
traj.Z = Z;

traj.Vx = Vx;
traj.Vy = Vy;
traj.Vz = Vz;
traj.V = V;

traj.Ax = Ax;
traj.Ay = Ay;
traj.Az = Az;
traj.A = Acc;

traj.Distance = Distance;

% Joint
traj.theta1 = theta1;
traj.theta2 = theta2;
traj.theta3 = theta3;

% MAP MATLAB MATHEMATICAL JOINT -> PHYSICAL ROBOT JOINT
traj.q1 = traj.theta2;
traj.q2 = traj.theta3;
traj.q3 = traj.theta1;

traj.theta1_dot = theta1_dot;
traj.theta2_dot = theta2_dot;
traj.theta3_dot = theta3_dot;

% VELOCITY MAPPING
traj.q1_dot = traj.theta2_dot;
traj.q2_dot = traj.theta3_dot;
traj.q3_dot = traj.theta1_dot;

traj.theta1_ddot = theta1_ddot;
traj.theta2_ddot = theta2_ddot;
traj.theta3_ddot = theta3_ddot;

% ACCELERATION MAPPING
traj.q1_ddot = traj.theta2_ddot;
traj.q2_ddot = traj.theta3_ddot;
traj.q3_ddot = traj.theta1_ddot;

%mapping 

[traj.q1,traj.q2,traj.q3] = ...
    Map_MathJoint_to_PhysicalJoint( ...
    traj.theta1, ...
    traj.theta2, ...
    traj.theta3);

[traj.q1_dot,traj.q2_dot,traj.q3_dot] = ...
    Map_MathJoint_to_PhysicalJoint( ...
    traj.theta1_dot, ...
    traj.theta2_dot, ...
    traj.theta3_dot);

[traj.q1_ddot,traj.q2_ddot,traj.q3_ddot] = ...
    Map_MathJoint_to_PhysicalJoint( ...
    traj.theta1_ddot, ...
    traj.theta2_ddot, ...
    traj.theta3_ddot);
% FK
traj.X_FK = X_FK;
traj.Y_FK = Y_FK;
traj.Z_FK = Z_FK;

% Error
traj.error_X = error_X;
traj.error_Y = error_Y;
traj.error_Z = error_Z;


end