function J = cost_function(xi)
    %COST_FUNCTION Computes the cost function for parameter optimization based
    %on overall error from simulated state to state from logged flight data
    %   INPUTS:
    %       - xi: a matrix which includes the simulated states across time
    %       steps
    %
    %   OUTPUTS:
    %       - J: a scalar representing the cost associated with the current
    %       parameter values and simulation to recorded data error

    % declare global variables
    dt = 0.2;
    global xhat;

    % code based on given MATLAB solution to homework problem
    N = length(xi)-1;
    Q = diag([2, 2, 1, 2, 2, 1, 0, 0, 0, 0, 0, 0]); % fix Q later to match appropriate state dimension
    J = 0;
    
    % fix xi/xhat indexing to match correct state dimension
    for i = 1:N
        J = J + dt*(xi(i,1:12) - xhat(i,1:12))*Q*(xi(i,1:12) - xhat(i,1:12))';
    end

end

