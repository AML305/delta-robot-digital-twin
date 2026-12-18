function [theta1, theta2, theta3] = Delta_Inverse_Kinematics(x_in, y_in, z_in)
    %#codegen
    % Inputs: x_in, y_in, z_in connected independently from outside (mm)
    % Outputs: theta1, theta2, theta3 (deg)

    x = x_in;
    y = y_in;
    z = z_in;

    %% ROBOT PARAMETERS (kept as in the original code)
    wB = 94;
    uP = 37.5;
    L  = 180.28;
    l  = 382;
    zB = 32;

    %% CHAIN 1
    theta1 = calc_theta_simulink(x, y, z, wB, uP, L, l, zB);

    %% CHAIN 2 
    x2 = -0.5*x + sqrt(3)/2*y;
    y2 = -sqrt(3)/2*x - 0.5*y;
    theta2 = calc_theta_simulink(x2, y2, z, wB, uP, L, l, zB);

    %% CHAIN 3 
    x3 = -0.5*x - sqrt(3)/2*y;
    y3 = sqrt(3)/2*x - 0.5*y;
    theta3 = calc_theta_simulink(x3, y3, z, wB, uP, L, l, zB);
end

function theta = calc_theta_simulink(xp, yp, zp, wB, uP, L, l, zB)
    % Define the reference points 
    yB = -wB;
    yP = yp - uP;
    zP = zp;
    
    % Projected radius r
    r = sqrt(l^2 - xp^2);
    
    %-----------------------------------------------------------------
    % SOLVE THE SYSTEM WITHOUT SYMS/SOLVE (derived from eq1 & eq2)
    % eq1: (yA - yB)^2 + (zA - zB)^2 = L^2
    % eq2: (yA - yP)^2 + (zA - zP)^2 = r^2
    %-----------------------------------------------------------------
    d_y = yP - yB;
    d_z = zP - zB;
    d_ic = sqrt(d_y^2 + d_z^2); % Distance between the two circle centres
    
    % Avoid math errors if the point is outside the workspace
    if d_ic > (L + r) || d_ic < abs(L - r) || d_ic < 1e-6
        theta = NaN;
        return;
    end
    
    % Apply plane geometry to find the intersection algebraically
    a = (L^2 - r^2 + d_ic^2) / (2 * d_ic);
    h_chord_sq = L^2 - a^2;
    if h_chord_sq < 0, h_chord_sq = 0; end
    h_chord = sqrt(h_chord_sq);
    
    y_chord = yB + (a * d_y) / d_ic;
    z_chord = zB + (a * d_z) / d_ic;
    
    % Gives 2 solutions yA, zA, equivalent to sol.yA and sol.zA
    yA1 = y_chord + (h_chord * d_z) / d_ic;
    zA1 = z_chord - (h_chord * d_y) / d_ic;
    
    yA2 = y_chord - (h_chord * d_z) / d_ic;
    zA2 = z_chord + (h_chord * d_y) / d_ic;
    
    %-----------------------------------------------------------------
    % PHYSICAL SOLUTION FILTER (original logic kept: idx = find(yA_all < yB))
    %-----------------------------------------------------------------
    if yA1 < yB
        yA = yA1;
        zA = zA1;
    elseif yA2 < yB
        yA = yA2;
        zA = zA2;
    else
        % If no solution satisfies the physical condition
        theta = NaN;
        return;
    end
    
    % Compute the angle with inverse sine in degrees (equivalent to the original asind)
    theta = asind((zA - zB) / L);
end