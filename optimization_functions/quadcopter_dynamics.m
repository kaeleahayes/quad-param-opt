function [c, ceq] = quadcopter_dynamics(xp)
    %QUADCOPTER_DYNAMICS Evaluates the quadcopter dynamics based on
    %previous states, inputs, and parameters
    %   INPUTS:
    %       - xp: a matrix including the model states, inputs to the
    %       model, and the parameters to be optimized
    %
    %   OUTPUTS:
    %       - c:
    %       - ceq:

    N = length(xp)-1;
    c = [];

    
end

