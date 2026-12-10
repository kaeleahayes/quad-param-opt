function [xdot] = dynamics_function(xupvec)
%DYNAMICS_FUNCTION Numerical dynamics of quadcopter based on the previous
%states, inputs, and parameters. Used in simulation for initial trajectory
%generation and in overall dynamics equation when called as a nonlinear
%optimization constraint
%
%   INPUTS: 
%       - xupvec: a vector of size (n+m+p)X1, where n, m, and p are the
%           number of states, inputs, and parameters respectively
%
%   OUTPUTS: 
%       - xdot: the resulting state derivatives transposed to a column 
%           vector for correct data handling

    % for simplicity, unpack xupvec into states, inputs, and parameters
    states = xupvec(1,1:12);
    pos = states(1:3);
    vel = states(4:6);
    orientation = angles_to_r_matrix(states(7:9));
    angular_vel = states(10:12);
    raw_PWM = xupvec(1,13:16);
    rotor_drag = xupvec(end);

    % hardcoded quadcopter parameters
    cD = rotor_drag;
    l = [];
    kF = [];
    kM = [];
    Jr = [];
    zW = [];
    J = [];
    A = [];
    C = [];
    D = [];

    % convert raw PWM values into rotor speeds
    a = [];
    b = [];
    w_rotor = a*raw_PWM + b;

    if isvector(w_rotor), w_rotor = w_rotor(:); end

    % update delta position
    dpos = vel;

    % define force and moment relationships with rotor speed
    Ftot = kF*sum(w_rotor.^2, 1);                     
    dist = l/sqrt(2);
    Mvec = [kF*dist*([-1 1 1 -1])*w_rotor.^2
            kF*dist*([-1 -1 1 1])*w_rotor.^2
            kM*([1 -1 1 -1]*w_rotor.^2)];            
    Mg = cross(angular_vel, Jr*([1 -1 1 -1]*w_rotor).*zW, 1);

    % calculate zB
    zB = orientation*zW;                    

    % velocity dynamics
    % zW world frame, zB body frame, g = 9.81
    % fix pmv references
    v_air = vel;
    dvel = -(9.81)*zW + (1/m)*(Ftot.*zB - ...
        orientation*D*(orientation')*v_air - orientation*A*angular_vel);

    % update delta orientation matrix
    z = zeros(1,N);
    skew_ang_vel = [0; angular_vel(3); -angular_vel(2); ...
                            -angular_vel(3); z; angular_vel(1); ...
                            angular_vel(2); -angular_vel(1); 0];
    dorientation_r_matrix = orientation*skew_ang_vel;
    dorientation = r_matrix_to_angles(dorientation_r_matrix);

    % update delta angular velocity
    dangular_vel = J \ (Mvec - cross(angular_vel, J*angular_vel, 1) ...
        - Mg - C*(orientation')*v_air- D*angular_vel);

    % compile states
    xdot = [dpos dvel dorientation dangular_vel];
end

