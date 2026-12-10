classdef quadcopter
    %QUADCOPTER Class defining the dynamics and energy model for the
    %specific quadcopter used in energy-based BXP experiments
    %   Detailed explanation goes here

    properties(SetAccess=private)

    end

    properties(SetAccess=public)
        energy_resource battery

        % dynamic states
        position
        velocity
        orientation
        angular_velocity
        d_position
        d_velocity
        d_orientation
        d_angular_velocity
        I_total

        % constants
        kF
        kM
        D 
        J 
        C
        A
        cd
        m
        h
        l
        a_max
        Jr
        kT
        kV

        % matrices
        pi_e3
        e3_skew
        E3
        zW
    end

    methods
        function obj = quadcopter(initialStates, a_max)
            %QUADCOPTER Construct an instance of this class
            %   Currently hardcoded for simplicity - we are only going to
            %   use this specific platform for now
            
            % Initialize battery
            obj.energy_resource = battery();

            % Initialize various orientation matrices
            obj.pi_e3 = diag([1, 1, 0]);
            obj.e3_skew = zeros(3);
            obj.e3_skew(1,2) = -1;
            obj.e3_skew(2,1) = 1;
            obj.E3 = diag([0 0 1]);
            obj.zW = [0 0 1]';

            % Initialize state values
            obj.position = initialStates(1:3);
            obj.velocity = initialStates(4:6);
            angles = initialStates(7:9);
            obj.angular_velocity = initialStates(10:12);

            % Create initial rotation matrix
            Rx = [1 0 0; 0 cos(angles(1)) -sin(angles(1)); 0 -sin(angles(1)) cos(angles(1))];
            Ry = [cos(angles(2)) 0 sin(angles(2)); 0 1 0; -sin(angles(2)) 0 cos(angles(2))];
            Rz = [cos(angles(3)) -sin(angles(3)) 0; sin(angles(3)) cos(angles(3)) 0; 0 0 1];

            % Specify orientation as compound rotation matrix 
            obj.orientation = Rz*Ry*Rx;

            % Assign platform values
            obj.h = 0.01;
            obj.l = 0.0726;
            obj.cd = 0.0183;
            obj.m = 0.281;
            obj.J = [0.0007 0 0; 0 0.0007 0; 0 0 0.00173];
            obj.a_max = a_max;
            obj.Jr = 1e-8;

            obj.A = 2*sqrt(obj.m*9.81)*obj.cd*obj.pi_e3;
            obj.C = 2*sqrt(obj.m*9.81)*obj.cd*obj.h*obj.e3_skew;
            obj.D = 2*sqrt(obj.m*9.81)*obj.cd*(obj.h^2*obj.pi_e3 + obj.l^2*obj.E3);

            obj.kF = 1.17e-6;
            obj.kM = 7.87e-9;
            obj.kV = 3.9786e2;
            obj.kT = 1/obj.kV;

            % Calculate required hover rotor speed
            w_hover = sqrt(obj.m*9.81/(4*obj.kF))*ones(4,1);

            % Initialize current
            obj = obj.calcCurrent(w_hover);

            % Evaluate dynamics to assign initial derivatives based on
            % current states and model parameters
            obj = obj.dynamics(0, [0 0 0], w_hover);

        end

        function obj = dynamics(obj, dt, v_wind, w_rotor)
            %DYNAMICS Evaluate the dynamics of the quadcopter
            %   INPUTS:
            %       - dt:      scalar or 1xN vector of time steps
            %       - v_wind:  3x1 or 3xN wind velocities
            %       - w_rotor: 4x1 or 4xN rotor speeds
            %   N queries are evaluated in parallel from the current state.
            %   States become 3xN (orientation 3x3xN) if N > 1.
            v_wind = v_wind.';


            if isvector(w_rotor), w_rotor = w_rotor(:); end
            N = max([size(w_rotor,2), size(v_wind,2), numel(dt), size(obj.velocity,2)]);
        
            % expand everything to N columns/pages
            w_rotor = w_rotor + zeros(4,N);
            v_wind  = v_wind  + zeros(3,N);
            w       = obj.angular_velocity + zeros(3,N);
            R       = obj.orientation + zeros(3,3,N);
            Rt      = pagetranspose(R);
            dt_p    = reshape(dt, 1, 1, []);          % for 3x3xN quantities
        
            % matrix (3x3 or 3x3xN) times 3xN vectors
            pmv = @(M, x) reshape(pagemtimes(M, reshape(x, 3, 1, [])), 3, []);
        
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
            v_air = v - v_wind;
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

        function w_rotor = calcDesiredThrust(obj, unit_dir)
            %CALCDESIREDTHRUST Evaluate the desired thrust direction for
            %motion in the desired x-y direction according to the expansion
            %   INPUTS:
            %       - unit_dir: Nx2 matrix specifying unit directions of
            %               expansion for N points
            %unit_dir = unit_dir(:);
            N = size(unit_dir, 1);

            wn = 15;
            Kp =  diag([0.0007 0.0007 0.00173])*wn^2;

            % Desired yaw is always 0
            psi_des = 0;

            % get desired accelerations
            a_des = obj.a_max.*unit_dir;
            
            % back out required net thrust
            F_vec = obj.m*(a_des + 9.81*repmat(obj.zW', [length(a_des) 1]));
            Ftot = vecnorm(F_vec, 2, 2);
            zB_des = F_vec./Ftot;

            xC = [cos(psi_des); sin(psi_des); 0];
            xC_op = repmat(xC', [length(zB_des), 1]);
            yB = cross(zB_des, xC_op); 
            yB = yB./vecnorm(yB, 2, 2);
            xB = cross(yB, zB_des);

            % build 3x3xN desired rotation matrices (columns xB, yB, zB)
            R_des = cat(2, permute(xB,     [2 3 1]), ...
                           permute(yB,     [2 3 1]), ...
                           permute(zB_des, [2 3 1]));
            
            % attitude error for each page 
            R  = obj.orientation;
            S  = pagemtimes(pagetranspose(R_des), R) - pagemtimes(pagetranspose(R), R_des);
            eR = 0.5*[S(3,2,:); S(1,3,:); S(2,1,:)];
            eR = reshape(eR, 3, N);
        
            Mvec = -Kp*eR;                          % 3xN
            
            d = obj.l/sqrt(2);
            Gamma = [ obj.kF      obj.kF      obj.kF      obj.kF
                     -obj.kF*d    obj.kF*d    obj.kF*d   -obj.kF*d
                     -obj.kF*d   -obj.kF*d    obj.kF*d    obj.kF*d
                      obj.kM     -obj.kM      obj.kM     -obj.kM];
            
            w2 = Gamma \ [Ftot'; Mvec];             % 4xN
            w_rotor = sqrt(max(w2, 0));             % 4xN, one column per direction

        end

        function [obj, w_rotor, dt] = quasiStaticStep(obj, dt, v_wind, unit_dir, indicesKept)
            % unit_dir: Nx2 or Nx3 directions; v_wind: Nx3; dt: scalar or 1xN
            N = size(unit_dir, 1);
            if size(unit_dir, 2) == 2, unit_dir = [unit_dir, zeros(N,1)]; end
            dt = dt(:).';                                   % scalar or 1xN
        
            pmv = @(M, x) reshape(pagemtimes(M, reshape(x, 3, 1, [])), 3, []);
        
            if length(indicesKept) <= length(obj.velocity)
                obj = obj.reIndex(indicesKept);
                dt = dt(indicesKept);
            elseif length(indicesKept) > length(obj.velocity) && length(dt)~=1
                NAppend = N - length(obj.velocity);
                obj.velocity = [obj.velocity zeros(3, NAppend)];
                obj.orientation = cat(3, obj.orientation, zeros(3, 3, NAppend));
                %need to make robust to changes larger than 1
                dt = [dt dt(end)*ones(1, NAppend)];
                obj.energy_resource.SOC = [obj.energy_resource.SOC, obj.energy_resource.SOC(end)*ones(1, NAppend)];
            end

            a_des = obj.a_max * unit_dir.';                 % 3xN
            v     = obj.velocity + zeros(3,N);
            v_air = v - v_wind.' ;                          % 3xN
            R     = obj.orientation + zeros(3,3,N);
            xC    = repmat([1; 0; 0], 1, N);                % psi_des = 0
        
            % fixed-point iteration: drag depends on R, R depends on drag
            for k = 1:3
                drag  = pmv(R, pmv(obj.A, pmv(pagetranspose(R), v_air)));
                F_vec = obj.m*(a_des + 9.81*obj.zW);   % 3xN
                Ftot  = vecnorm(F_vec, 2, 1);                 % 1xN
                zB    = F_vec ./ Ftot;
                yB    = cross(zB, xC, 1);
                yB    = yB ./ vecnorm(yB, 2, 1);
                xB    = cross(yB, zB, 1);
                R     = cat(2, permute(xB,[1 3 2]), permute(yB,[1 3 2]), permute(zB,[1 3 2]));
            end
        
            w_rotor = repmat(sqrt(Ftot/(4*obj.kF)), 4, 1);    % 4xN, equal speeds
        
            % store derivatives (attitude is imposed, so no rotational motion)
            obj.d_position         = v;
            obj.d_velocity         = -9.81*obj.zW + (Ftot.*zB - drag)/obj.m;
            obj.d_orientation      = zeros(3,3,N);
            obj.d_angular_velocity = zeros(3,N);
        
            % update states
            obj.orientation      = R;
            obj.angular_velocity = zeros(3,N);
            obj.velocity         = v + dt.*obj.d_velocity;
            obj.position         = obj.position + dt.*obj.velocity;
        end

        function obj = calcCurrent(obj, w_rotor)
            obj.I_total = sum(obj.kM/obj.kT*w_rotor.^2, 1);
        end

        function obj = reIndex(obj, indicesKept)
            obj.position = obj.position(:, indicesKept);
            obj.velocity = obj.velocity(:, indicesKept);
            obj.orientation = obj.orientation(:,:, indicesKept);
            obj.angular_velocity = obj.angular_velocity(:,indicesKept);
            obj.d_position = obj.d_position(:, indicesKept);
            obj.d_velocity = obj.d_velocity(:, indicesKept);
            obj.d_orientation = obj.d_orientation(:, :, indicesKept);
            obj.d_angular_velocity = obj.d_angular_velocity(:, indicesKept);
            obj.energy_resource.SOC = obj.energy_resource.SOC(indicesKept);
        end
    end
end