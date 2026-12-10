function [angles] = r_matrix_to_angles(R)
%R_MATRIX_TO_ANGLES Utility function converting rotation matrix (angle form
%used in dynamics calculations) to raw angles (state used in optimization
%framework)
%   
%   INPUTS:
%       - R: a 3x3 rotation matrix as defined in quadcopter dynamics
%
%   OUTPUTS:
%       - angles: a 3x1 vector returning the [roll; pitch; yaw] angles
    pitch = -asin(max(-1, min(1, R(3,1))));
    roll = atan2(R(3,2), R(3,3));
    yaw = atan2(R(2,1), R(1,1));
    angles = [roll; pitch; yaw];
end

