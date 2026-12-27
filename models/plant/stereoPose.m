function [p, R] = stereoPose(S)
%STEREOPOSE STEREO optical frame in base_link: origin p (3x1), R = R_B_cam
%   (columns: optical x right, y down, z along the camera axis, pitched up
%   by S.pitch_up). S = params.sensors.stereo.
%#codegen
p = S.xyz(:);
z = [cos(S.pitch_up); 0; sin(S.pitch_up)];
x = [0; -1; 0];
R = [x, cross(z, x), z];
end
