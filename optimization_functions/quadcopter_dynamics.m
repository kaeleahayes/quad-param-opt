function [c, ceq] = quadcopter_dynamics(xp)
    %QUADCOPTER_DYNAMICS Gives quadcopter dynamics as numerical constraints
    %for use with fmincon
    %   INPUTS:
    %       - xp: a matrix including the model states, inputs to the
    %       model, and the parameters to be optimized
    %
    %   OUTPUTS:
    %       - c:
    %       - ceq:

    % declare global variables
    global t; global u; global xhat;
    dt = 0.2;

    N = length(xp)-1;
    rotor_drag = xp(N+1,1);
    c = [];

    xsim = ones(N, 12);
    xsim(1, 1:12) = xhat(1, 1:12);

    u_concat = [u; zeros(1,4)];
    for j = 2:N
        % update only translation dynamics
        xup = [xsim(j-1,1:6), xhat(j-1,7:12), u(j-1,:), xp(N+1,1)];
        xupdate = dt.*dynamics_function([xup]);
        posupdate = xupdate(1:2);
        velupdate = xupdate(4:6);
        orupdate = xhat(j, 7:9);
        omegaupdate = xhat(j, 10:12);

        % use model dynamics to update xpi0 at next time step
        xsim(j,:) = [xsim(j-1, 1:2) + posupdate, xhat(j,3), xsim(j-1, 4:5) + velupdate(1:2), xhat(j,6), orupdate, omegaupdate];

%         xup = [xsim(j-1,1:2), xhat(j-1,3), xsim(j-1,4:6), xhat(j-1,7:9), xhat(j-1,10:12), u(j-1, :), xp(N+1,1)];
%         xsim(j,1:12) = xsim(j-1,1:12) + (dt.*dynamics_function(xup));
    end
    
    ceq = xp(1:N-1,1:6) - xsim(1:N-1,1:6);
end

