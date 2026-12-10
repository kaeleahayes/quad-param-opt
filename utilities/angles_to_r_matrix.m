function R = angles_to_r_matrix(angles)
%ANGLES_TO_R_MATRIX Utility function to convert list of angles (as given in
%quadcopter state vector) to a rotation matrix (as used in quadcopter
%dynamics calculations
%   INPUTS: 
%       - angles: a 3x1 vector containing [roll; pitch; yaw]
%
%   OUTPUTS:
%       - R: a 3x3 rotation matrix

    % unpack angles
    phi = angles(1); 
    theta = angles(2); 
    psi = angles(3);

    % create rotation matrix
    Rx = [1 0 0; 0 cos(phi) -sin(phi); 0 sin(phi) cos(phi)];
    Ry = [cos(theta) 0 sin(theta); 0 1 0; -sin(theta) 0 cos(theta)];
    Rz = [cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];
    R = Rz*Ry*Rx;

end

