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
%       - xdot: the resulting state derivatives transposed to a row 
%           vector for correct data handling

    % for simplicity, unpack xupvec into states, inputs, and parameters
    states = xupvec(1,1:12);
    pos = states(1:3)';
    vel = states(4:6)';
    orientation = angles_to_r_matrix(states(7:9));
    angular_vel = states(10:12)';
    raw_PWM = xupvec(1,13:16);
    rotor_drag = xupvec(end);

    % rotation frames
    pi_e3 = diag([1, 1, 0]);
    E3 = diag([0 0 1]);
    e3_skew = zeros(3);
    e3_skew(1,2) = -1;
    e3_skew(2,1) = 1;

    % hardcoded quadcopter parameters
    cD = rotor_drag;
    h = 0.01;
    l = 0.0726;
    kF = 1.17E-6;
    kM = 7.87E-9;
    Jr = 1E-8;
    zW = [0; 0; 1];
    m = 0.281;
    J = [7E-4 0 0; 0 7E-4 0; 0 0 1.73E-3];
    A = 2*sqrt(m*9.81)*cD*pi_e3;
    C = 2*sqrt(m*9.81)*cD*h*e3_skew;
    D = 2*sqrt(m*9.81)*cD*(h^2*pi_e3 + l^2*E3);

    % convert raw PWM values into rotor speeds
    a = 0.032;
    b = -108.736;
    %b_i = 1.0e+02 *[-1.671641171416325  -1.735666771416326  -2.012479571416325  -0.973887571416325];
    w_rotor = a*raw_PWM + b;

    neg_idx = w_rotor < 0;
    w_rotor(neg_idx) = 0;

    if isvector(w_rotor), w_rotor = w_rotor(:); end

    % update delta position
    dpos = vel;

    % define force and moment relationships with rotor speed
    Ftot = kF*sum(w_rotor.^2);        
    dist = l/sqrt(2);
    Mvec = [kF*dist*([-1 1 1 -1])*w_rotor.^2
            kF*dist*([-1 -1 1 1])*w_rotor.^2
            kM*([1 -1 1 -1]*w_rotor.^2)];            
    Mg = cross(angular_vel, (Jr*([1 -1 1 -1]*w_rotor).*zW));

    % calculate zB
    zB = orientation*zW;                    

    % velocity dynamics
    % zW world frame, zB body frame, g = 9.81
    % fix pmv references
    v_air = vel;
    dvel = -(9.81)*zW + (1/m)*(Ftot.*zB - ...
        orientation*A*(orientation')*v_air);
    if Ftot == 0 && all(w_rotor == 0); dvel(3) = 0; end;

    % update delta orientation matrix
    skew_ang_vel = [0 angular_vel(3) -angular_vel(2); ...
                            -angular_vel(3) 0 angular_vel(1); ...
                            angular_vel(2) -angular_vel(1) 0];
    dorientation_r_matrix = orientation*skew_ang_vel;
    T = [1  sin(states(7))*tan(states(8))  cos(states(7))*tan(states(8));
     0  cos(states(7))            -sin(states(7));
     0  sin(states(7))/cos(states(8))  cos(states(7))/cos(states(8))];
    dorientation = T*angular_vel;
    %dorientation = r_matrix_to_angles(dorientation_r_matrix);

    % update delta angular velocity
    dangular_vel = J \ (Mvec - cross(angular_vel, J*angular_vel, 1) ...
        - Mg - C*(orientation')*v_air- D*angular_vel);

    % compile states
    xdot = [dpos' dvel' dorientation' dangular_vel'];
end

