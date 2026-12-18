function [x_alg, y_alg, z_alg] = Delta_Forward_Kinematics(theta1_deg, theta2_deg, theta3_deg)
    %#codegen
    % DELTA ROBOT FORWARD KINEMATICS
    % Inputs: 
    %   - theta1_deg, theta2_deg, theta3_deg: active joint angles from the input boxes (unit: deg)
    % Outputs:
    %   - x_alg, y_alg, z_alg: end-effector coordinates (mm)

    % ==========================================================
    % FIXED ROBOT PARAMETERS (from the robot's parameter set)
    % ==========================================================
    Wb = 94;
    Up = 37.5;
    L  = 180.28;
    l  = 382;
    h  = 32; % zB in the inverse kinematics code

    % Convert degrees to radians
    theta1 = deg2rad(theta1_deg);
    theta2 = deg2rad(theta2_deg);
    theta3 = deg2rad(theta3_deg);

    % Moving platform parameters
    Sp = sqrt(3)*Up;
    Wp = Up/2;

    % Centres of the spheres Aiv (merged from the Ai computation step)
    x1 = 0;
    y1 = -Wb - L*cos(theta1) + Up;
    z1 = h + L*sin(theta1);

    x2 = sqrt(3)/2*(Wb + L*cos(theta2)) - Sp/2;
    y2 = 1/2*(Wb + L*cos(theta2)) - Wp;
    z2 = h + L*sin(theta2);

    x3 = -sqrt(3)/2*(Wb + L*cos(theta3)) + Sp/2;
    y3 = 1/2*(Wb + L*cos(theta3)) - Wp;
    z3 = h + L*sin(theta3);

    % Linear equations of the intersection
    a1 = 2*(x1-x2);  b1 = 2*(y1-y2);  c1 = 2*(z1-z2);
    a2 = 2*(x1-x3);  b2 = 2*(y1-y3);  c2 = 2*(z1-z3);

    d1 = (x1^2 + y1^2 + z1^2) - (x2^2 + y2^2 + z2^2);
    d2 = (x1^2 + y1^2 + z1^2) - (x3^2 + y3^2 + z3^2);

    % Determinant of the linear system
    Delta = a1*b2 - a2*b1;
    if abs(Delta) < 1e-12
        error('Robot is in a singular configuration (Delta = 0)');
    end

    % Coefficients expressing x, y in terms of z: x = f1 + f2*z; y = f3 + f4*z
    f1 = (d1*b2 - d2*b1)/Delta;
    f2 = -(c1*b2 - c2*b1)/Delta;
    f3 = (a1*d2 - a2*d1)/Delta;
    f4 = -(a1*c2 - a2*c1)/Delta;

    % Quadratic coefficients in z: Aq*z^2 + Bq*z + Cq = 0
    Aq = f2^2 + f4^2 + 1;
    Bq = 2*f2*(f1 - x1) + 2*f4*(f3 - y1) - 2*z1;
    Cq = (f1 - x1)^2 + (f3 - y1)^2 + z1^2 - l^2;

    % Solve the quadratic with the discriminant delta_q instead of roots()
    delta_q = Bq^2 - 4*Aq*Cq;
    if delta_q < 0
        error('Point is outside the workspace (no real solution)');
    end

    % The Delta robot works in the negative half-space (end effector pointing down)
    % Choose the most negative root z < 0 (lower position)
    z_sol1 = (-Bq + sqrt(delta_q)) / (2*Aq);
    z_sol2 = (-Bq - sqrt(delta_q)) / (2*Aq);
    
    % Take the negative root
    if z_sol1 < 0 && z_sol2 < 0
        z_alg = min(z_sol1, z_sol2);
    elseif z_sol1 < 0
        z_alg = z_sol1;
    else
        z_alg = z_sol2;
    end

    % Back-compute x, y from z
    x_alg = f1 + f2*z_alg;
    y_alg = f3 + f4*z_alg;
end
