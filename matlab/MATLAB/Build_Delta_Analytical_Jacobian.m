%% Build_Delta_Analytical_Jacobian.m
% Build analytical Jacobian for Delta Robot
%
% q1, q2, q3 : rad
% X, Y, Z    : mm
% J          : mm/rad

clear;
clc;

fprintf('=============================================\n');
fprintf(' BUILD DELTA ANALYTICAL JACOBIAN\n');
fprintf('=============================================\n\n');

%% ============================================================
% 1. Delta Robot parameters
% =============================================================

Wb = 94;
Up = 37.5;
L  = 180.28;
l  = 382;
h  = 32;

%% ============================================================
% 2. Symbolic joint variables
% =============================================================

q1 = sym('q1', 'real');
q2 = sym('q2', 'real');
q3 = sym('q3', 'real');

fprintf('Symbolic variables:\n');
fprintf('q1 = theta1\n');
fprintf('q2 = theta2\n');
fprintf('q3 = theta3\n');
fprintf('Unit = rad\n\n');

%% ============================================================
% 3. Geometry constants
% =============================================================

Sp = sqrt(3)*Up;
Wp = Up/2;

%% ============================================================
% 4. Upper arm / elbow positions
%
% This is the same geometry as Delta_Forward_Kinematics.m
% =============================================================

% Arm 1
x1 = sym(0);
y1 = -Wb - L*cos(q1) + Up;
z1 = h + L*sin(q1);

% Arm 2
x2 = sqrt(3)/2*(Wb + L*cos(q2)) - Sp/2;
y2 = 1/2*(Wb + L*cos(q2)) - Wp;
z2 = h + L*sin(q2);

% Arm 3
x3 = -sqrt(3)/2*(Wb + L*cos(q3)) + Sp/2;
y3 = 1/2*(Wb + L*cos(q3)) - Wp;
z3 = h + L*sin(q3);

%% ============================================================
% 5. Algebraic FK
%
% Same derivation as current numerical FK
% =============================================================

a1 = 2*(x1-x2);
b1 = 2*(y1-y2);
c1 = 2*(z1-z2);

a2 = 2*(x1-x3);
b2 = 2*(y1-y3);
c2 = 2*(z1-z3);

d1 = (x1^2 + y1^2 + z1^2) ...
   - (x2^2 + y2^2 + z2^2);

d2 = (x1^2 + y1^2 + z1^2) ...
   - (x3^2 + y3^2 + z3^2);

Delta = a1*b2 - a2*b1;

%% ============================================================
% 6. Intermediate coefficients
% =============================================================

f1 = (d1*b2 - d2*b1)/Delta;

f2 = -(c1*b2 - c2*b1)/Delta;

f3 = (a1*d2 - a2*d1)/Delta;

f4 = -(a1*c2 - a2*c1)/Delta;

%% ============================================================
% 7. Quadratic equation for Z
% =============================================================

Aq = f2^2 + f4^2 + 1;

Bq = 2*f2*(f1-x1) ...
   + 2*f4*(f3-y1) ...
   - 2*z1;

Cq = (f1-x1)^2 ...
   + (f3-y1)^2 ...
   + z1^2 ...
   - l^2;

Delta_q = Bq^2 - 4*Aq*Cq;

%% ============================================================
% 8. Select the normal operating branch
%
% Current numerical FK selects the negative-Z solution
% for the normal working configuration.
% =============================================================

z = (-Bq - sqrt(Delta_q))/(2*Aq);

%% ============================================================
% 9. Forward kinematics
% =============================================================

X = simplify(f1 + f2*z);
Y = simplify(f3 + f4*z);
Z = simplify(z);

fprintf('Symbolic FK created.\n');

%% ============================================================
% 10. Analytical Jacobian
% =============================================================

fprintf('Calculating analytical Jacobian...\n');

J = jacobian([X; Y; Z], [q1 q2 q3]);

fprintf('Jacobian calculated.\n');

%% ============================================================
% 11. Simplify Jacobian
% =============================================================

fprintf('Simplifying Jacobian...\n');

J = simplify(J, 'Steps', 50);

fprintf('Jacobian simplified.\n\n');

%% ============================================================
% 12. Display FK
% =============================================================

fprintf('---------------------------------------------\n');
fprintf('Symbolic X(q):\n');
disp(X);

fprintf('---------------------------------------------\n');
fprintf('Symbolic Y(q):\n');
disp(Y);

fprintf('---------------------------------------------\n');
fprintf('Symbolic Z(q):\n');
disp(Z);

fprintf('---------------------------------------------\n');
fprintf('Analytical Jacobian J(q):\n');
disp(J);

%% ============================================================
% 13. Save symbolic model
% =============================================================

save('Delta_Symbolic_Model.mat', ...
    'q1','q2','q3', ...
    'X','Y','Z','J');

fprintf('\nSymbolic model saved:\n');
fprintf('Delta_Symbolic_Model.mat\n');

%% ============================================================
% 14. Generate reusable MATLAB function
% =============================================================

fprintf('\nGenerating Delta_Analytical_Jacobian.m ...\n');

matlabFunction(J, ...
    'File', 'Delta_Analytical_Jacobian', ...
    'Vars', {q1,q2,q3}, ...
    'Outputs', {'J'});

fprintf('Generated successfully:\n');
fprintf('Delta_Analytical_Jacobian.m\n');

%% ============================================================
% 15. Generate symbolic FK function for validation
% =============================================================

fprintf('\nGenerating symbolic FK function...\n');

matlabFunction(X,Y,Z, ...
    'File', 'Delta_Symbolic_FK', ...
    'Vars', {q1,q2,q3}, ...
    'Outputs', {'X','Y','Z'});

fprintf('Generated successfully:\n');
fprintf('Delta_Symbolic_FK.m\n');

%% ============================================================
% END
% =============================================================

fprintf('\n=============================================\n');
fprintf(' BUILD COMPLETE\n');
fprintf('=============================================\n');