function [q1,q2,q3] = Map_MathJoint_to_PhysicalJoint( ...
    theta1,theta2,theta3)

    % MATLAB mathematical order
    %
    % theta1 = Mathematical axis 1
    % theta2 = Mathematical axis 2
    % theta3 = Mathematical axis 3
    %
    % Physical robot order
    %
    % q1 = Channel 1 = theta2
    % q2 = Channel 2 = theta3
    % q3 = Channel 3 = theta1

    q1 = theta2;
    q2 = theta3;
    q3 = theta1;

end