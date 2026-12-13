function [J, xw] = cd_cost(cd, dt, W)
    global u xhat
    N  = size(xhat,1);
    xw = nan(N,6);                    % windowed simulated states [pos vel]
    J  = 0;
    for s = 1:W:N-W
        x = xhat(s,1:6);              % reset to measured state
        xw(s,:) = x;
        for j = s+1:s+W
            xup = [x, xhat(j-1,7:12), u(j-1,:), cd];
            xd  = dynamics_function(xup);
            x = [x(1:2)+dt*x(4:5), xhat(j,3), x(4:5)+dt*xd(4:5), xhat(j,6)];
            xw(j,:) = x;
            e = x(1:2) - xhat(j,1:2);
            J = J + e*e.';
        end
    end
end