clc;
clear;
close all;

% ROBOT PARAMETERS

Wb = 94;       % mm
Up = 37.5;     % mm

L  = 180.28;   % mm
l  = 382;      % mm

h  = 32;       % mm

% MOVING PLATFORM PARAMETERS

Sp = sqrt(3)*Up;
Wp = Up/2;

theta_range = -30:1:30;

X = [];
Y = [];
Z = [];

% SWEEP THE JOINT SPACE

for theta1_deg = theta_range

    for theta2_deg = theta_range

        for theta3_deg = theta_range

            theta1 = deg2rad(theta1_deg);
            theta2 = deg2rad(theta2_deg);
            theta3 = deg2rad(theta3_deg);

            % COORDINATES OF A1 A2 A3

            A1 = [...
                0;
               -(Wb + L*cos(theta1));
                h + L*sin(theta1)];

            A2 = [...
                sqrt(3)/2*(Wb + L*cos(theta2));
                1/2*(Wb + L*cos(theta2));
                h + L*sin(theta2)];

            A3 = [...
               -sqrt(3)/2*(Wb + L*cos(theta3));
                1/2*(Wb + L*cos(theta3));
                h + L*sin(theta3)];

            % SPHERE CENTRES

            A1v = [...
                0;
               -(Wb + L*cos(theta1)) + Up;
                h + L*sin(theta1)];

            A2v = [...
                sqrt(3)/2*(Wb + L*cos(theta2)) ...
                - sqrt(3)/2*Up;

                1/2*(Wb + L*cos(theta2)) ...
                - 1/2*Up;

                h + L*sin(theta2)];

            A3v = [...
               -sqrt(3)/2*(Wb + L*cos(theta3)) ...
                + sqrt(3)/2*Up;

                1/2*(Wb + L*cos(theta3)) ...
                - 1/2*Up;

                h + L*sin(theta3)];

            % SPHERE CENTRE COORDINATES

            x1 = A1v(1);
            y1 = A1v(2);
            z1 = A1v(3);

            x2 = A2v(1);
            y2 = A2v(2);
            z2 = A2v(3);

            x3 = A3v(1);
            y3 = A3v(2);
            z3 = A3v(3);

            % LINEAR SYSTEM

            a1 = 2*(x1-x2);
            b1 = 2*(y1-y2);
            c1 = 2*(z1-z2);

            a2 = 2*(x1-x3);
            b2 = 2*(y1-y3);
            c2 = 2*(z1-z3);

            d1 = (x1^2+y1^2+z1^2) ...
               - (x2^2+y2^2+z2^2);

            d2 = (x1^2+y1^2+z1^2) ...
               - (x3^2+y3^2+z3^2);

            Delta = a1*b2 - a2*b1;

            % SKIP SINGULAR CONFIGURATIONS

            if abs(Delta) < 1e-8
                continue;
            end

            % x = f1 + f2*z
            % y = f3 + f4*z
            f1 = (d1*b2 - d2*b1)/Delta;
            f2 = -(c1*b2 - c2*b1)/Delta;

            f3 = (a1*d2 - a2*d1)/Delta;
            f4 = -(a1*c2 - a2*c1)/Delta;

            % QUADRATIC EQUATION IN z

            Aq = f2^2 + f4^2 + 1;

            Bq = 2*f2*(f1-x1) ...
               + 2*f4*(f3-y1) ...
               - 2*z1;

            Cq = (f1-x1)^2 ...
               + (f3-y1)^2 ...
               + z1^2 ...
               - l^2;

            Delta_q = Bq^2 - 4*Aq*Cq;

            if Delta_q < 0
                continue;
            end

            z_sol = roots([Aq Bq Cq]);

            z_sol = real(z_sol(abs(imag(z_sol))<1e-8));

            z_sol = z_sol(z_sol<0);

            if isempty(z_sol)
                continue;
            end

           
            % CHOOSE THE z < 0 ROOT

            z = min(z_sol);

            x = f1 + f2*z;
            y = f3 + f4*z;

            % STORE THE POINT

            X(end+1) = x;
            Y(end+1) = y;
            Z(end+1) = z;

        end
    end
end

% WORKSPACE 

figure;

scatter3(X,Y,Z,5,Z,'filled');

grid on;
axis equal;

xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');

title('Workspace Delta Robot');

view(135,25);

colormap(jet);      % Colour map
cb = colorbar;      % Show the colour bar

cb.Label.String = 'Z (mm)';
cb.FontSize = 12;

% WORKSPACE LIMITS

fprintf('\n');
fprintf('===== WORKSPACE =====\n');

fprintf('Xmin = %.3f mm\n',min(X));
fprintf('Xmax = %.3f mm\n',max(X));

fprintf('Ymin = %.3f mm\n',min(Y));
fprintf('Ymax = %.3f mm\n',max(Y));

fprintf('Zmin = %.3f mm\n',min(Z));
fprintf('Zmax = %.3f mm\n',max(Z));

% FARTHEST POINT

R = sqrt(X.^2 + Y.^2 + Z.^2);

[Rmax,idmax] = max(R);
[Rmin,idmin] = min(R);

fprintf('\n');
fprintf('===== FARTHEST POINT =====\n');

fprintf('X = %.3f mm\n',X(idmax));
fprintf('Y = %.3f mm\n',Y(idmax));
fprintf('Z = %.3f mm\n',Z(idmax));

fprintf('Distance = %.3f mm\n',Rmax);

% NEAREST POINT

fprintf('\n');
fprintf('===== NEAREST POINT =====\n');

fprintf('X = %.3f mm\n',X(idmin));
fprintf('Y = %.3f mm\n',Y(idmin));

fprintf('Z = %.3f mm\n',Z(idmin));

fprintf('Distance = %.3f mm\n',Rmin);

% XZ SECTION

idx = abs(Y) < 5;

figure;
scatter(X(idx),Z(idx),5,'filled');
grid on;
axis equal;

xlabel('X (mm)');
ylabel('Z (mm)');
title('XZ section');

% YZ SECTION

idx = abs(X) < 5;

figure;
scatter(Y(idx),Z(idx),5,'filled');
grid on;
axis equal;

xlabel('Y (mm)');
ylabel('Z (mm)');
title('YZ section');

% XY SECTION

z_mid = mean(Z);

idx = abs(Z-z_mid) < 5;

figure;
scatter(X(idx),Y(idx),5,'filled');
grid on;
axis equal;

xlabel('X (mm)');
ylabel('Y (mm)');
title('XY section');