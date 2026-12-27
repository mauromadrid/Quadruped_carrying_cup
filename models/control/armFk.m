function [p, R, J] = armFk(q, tcp)
%ARMFK Z1 forward kinematics in base_link: TCP position p, orientation R and
%   geometric Jacobian J = [Jv; Jw] (6 x 6, base frame) for the 6 arm joints
%   q (rad). tcp: point in the gripperStator frame (default the TCP,
%   params.robot.tcp_offset). Chain from robot/b2z1.urdf (b2z1Tree): every
%   joint origin is a pure translation; axes z y y y z x.
%#codegen
if nargin < 2, tcp = [0.13; 0; 0]; end
off = [0.05 0 0.088 + 0.0585; 0 0 0.045; -0.35 0 0; 0.218 0 0.057; 0.07 0 0; 0.0492 0 0]';
ax = [3 2 2 2 3 1];
T = eye(3); o = zeros(3, 1);
Z = zeros(3, 6); O = zeros(3, 6);
for k = 1:6
    o = o + T * off(:, k);
    T = T * axisRot(ax(k), q(k));
    Z(:, k) = T(:, ax(k));
    O(:, k) = o;
end
p = o + T * ([0.051; 0; 0] + tcp(:));
R = T;
J = zeros(6, 6);
for k = 1:6
    J(1:3, k) = cross(Z(:, k), p - O(:, k));
    J(4:6, k) = Z(:, k);
end
end

function R = axisRot(a, t)
c = cos(t); s = sin(t);
switch a
    case 1, R = [1 0 0; 0 c -s; 0 s c];
    case 2, R = [c 0 s; 0 1 0; -s 0 c];
    otherwise, R = [c -s 0; s c 0; 0 0 1];
end
end
