function [pS, RS] = lidarPose(m, pB, RB)
%LIDARPOSE World pose of a lidar mount m (params.sensors.lid_f / lid_r) on a base at pB, RB.
%#codegen
th = pi / 2 + m.pitch_down;
Ry = [cos(th) 0 sin(th); 0 1 0; -sin(th) 0 cos(th)];
Rz = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1];
RS = RB * Rz * Ry;
pS = pB(:) + RB * m.xyz(:);
end