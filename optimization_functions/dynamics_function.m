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

    % hardcoded quadcopter parameters
    l = [];

    % for simplicity, unpack xupvec
    states = xupvec(1,1:12);
    raw_PWM = xupvec(1,13:16);
    params = xupvec(end);

    % convert raw PWM values into rotor speeds
    a = [];
    b = [];
    w_rotor = a*raw_PWM + b;

    if isvector(w_rotor), w_rotor = w_rotor(:); end


    % define force and moment relationships with rotor speed
    Ftot = obj.kF*sum(w_rotor.^2, 1);                       % 1xN
    dist = obj.l/sqrt(2);
    Mvec = [obj.kF*dist*([-1 1 1 -1])*w_rotor.^2
            obj.kF*dist*([-1 -1 1 1])*w_rotor.^2
            obj.kM*([1 -1 1 -1]*w_rotor.^2)];               % 3xN
    Mg = cross(w, obj.Jr*([1 -1 1 -1]*w_rotor).*obj.zW, 1); % 3xN

    % calculate zB
    zB = pmv(R, obj.zW + zeros(3,N));                       % 3xN


    % update delta velocity
    v       = obj.velocity + zeros(3,N);
    v_air = v;
    % zW world frame, zB body frame, g = 9.81
    obj.d_velocity = -(9.81)*obj.zW + (1/obj.m)*(Ftot.*zB - pmv(R, pmv(obj.D, pmv(Rt, v_air))) - pmv(R, pmv(obj.A, w)));
    obj.velocity = v + dt.*obj.d_velocity;

    % update delta position
    obj.d_position = v;

    % update delta orientation matrix
    z = zeros(1,N);
    skew_ang_vel = reshape([z; w(3,:); -w(2,:); ...
                            -w(3,:); z; w(1,:); ...
                            w(2,:); -w(1,:); z], 3, 3, N);
    obj.d_orientation = pagemtimes(R, skew_ang_vel);

    % update delta angular velocity
    obj.d_angular_velocity = obj.J \ (Mvec - cross(w, obj.J*w, 1) ...
        - Mg - pmv(obj.C, pmv(Rt, v_air)) - obj.D*w);

    obj = obj.calcCurrent(w_rotor);
    obj.energy_resource = obj.energy_resource.battDynamics(dt, obj);

    % update all states with forward euler
    obj.position = obj.position + dt.*obj.d_position;
    obj.orientation = R + dt_p.*obj.d_orientation;
    obj.angular_velocity = w + dt.*obj.d_angular_velocity;
end

