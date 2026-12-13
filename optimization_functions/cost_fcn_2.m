function J = cost_fcn_2(xi)
    global u xhat
    dt = 0.2;
    X  = reshape(xi, [], 12);
    N  = size(xhat,1);
    cd = X(N+1,1);
    xsim = zeros(N,6);
    xsim(1,:) = xhat(1,1:6);
    for j = 2:N
        xup = [xsim(j-1,:), xhat(j-1,7:12), u(j-1,:), cd];
        xd  = dynamics_function(xup);
        xsim(j,:) = xsim(j-1,:) + dt*xd(1:6);
        xsim(j,[3 6]) = xhat(j,[3 6]);
    end
    e = xsim - xhat(:,1:6);
    J = dt*sum(sum((e*diag([2 2 1 2 2 1])).*e, 2));
end