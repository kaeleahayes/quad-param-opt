function [J, xw] = cd_cost(p, dt, W)
    global u xhat
    kw = p(1);
    %cd must be greater than 
    cd = max(p(2), 0);             
    N  = size(xhat,1);
    xw = nan(N,6);
    J  = 0;
    % state-based q matrix
    Q = diag([10, 10, 1, 10, 10, 1]);
    for horizonidx = 1:W:N-W
        x = xhat(horizonidx,1:6);
        xw(horizonidx,:) = x;
        for j = horizonidx+1:horizonidx+W
            xup = [x, xhat(j-1,7:12), kw*u(j-1,:), cd];
            xd  = dynamics_function(xup);
            x = [x(1:2)+dt*x(4:5), xhat(j,3), x(4:5)+dt*xd(4:5), xhat(j,6)];
            xw(j,:) = x;
            e = x(1:6) - xhat(j,1:6);
            J = J + e*Q*e.';
        end
    end
end