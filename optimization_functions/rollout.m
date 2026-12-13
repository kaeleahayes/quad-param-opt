function xsim = rollout(cd)
    global u xhat
    dt = 0.01;                             % match your other functions
    N = size(xhat,1);
    xsim = zeros(N,6);
    xsim(1,:) = xhat(1,1:6);
    for j = 2:N
        xup = [xsim(j-1,:), xhat(j-1,7:12), u(j-1,:), cd];
        xd  = dynamics_function(xup);
        xsim(j,:) = [xsim(j-1,1:2) + dt*xd(1:2), xhat(j,3), ...
                     xsim(j-1,4:5) + dt*xd(4:5), xhat(j,6)];
    end
end