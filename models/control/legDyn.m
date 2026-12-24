function [M, Gm] = legDyn(q, leg)
%LEGDYN Joint-space mass matrix of one leg on a fixed base, with rotors.
%   q = [hip; thigh; calf] of leg 1..4 = FR FL RR RL. Link masses, centres and
%   inertias from robot/b2z1.urdf (b2z1Tree), written for the FR leg; the others
%   are its mirror images (tests/control/tLegLimits.m compares all four with the
%   robot model). Gm (3x3): joint torques that hold the leg's weight = Gm * R'
%   [0; 0; 9.81], R the base orientation.
%#codegen
[~, sy, l1, l2, ~] = legGeom(leg);
sx = 1; if leg > 2, sx = -1; end
m = [2.9464 4.8094 0.53];                        % kg: hip (thigh rotor), thigh (calf rotor), calf (foot)
com = [-0.008442 * sx, sy * -0.01002, 0.0002395; ...  % m, link frames
       -0.005922, sy * -0.03352, -0.05455; ...
        0.007921, 0, -0.1809]';
% [Ixx Iyy Izz Ixz] about the link frame's origin (the products with y are below 1e-3)
Io = [0.003085 0.005049 0.00421 0; 0.08319 0.07689 0.01422 -0.005295; 0.03412 0.0343 0.0004407 0.0009858];
O = [0 0 0; 0 sy * l1 0; 0 sy * l1 0]';              % joint origins with the leg at q = 0, hip frame
ch = cos(q(1)); sh = sin(q(1));
Rh = [1 0 0; 0 ch -sh; 0 sh ch];
c2 = cos(q(2)); s2 = sin(q(2)); c3 = cos(q(2) + q(3)); s3 = sin(q(2) + q(3));
R2 = Rh * [c2 0 s2; 0 1 0; -s2 0 c2];
R3 = Rh * [c3 0 s3; 0 1 0; -s3 0 c3];
O(:, 2) = Rh * O(:, 2);
O(:, 3) = O(:, 2) + R2 * [0; 0; -l2];
Z = [1 0 0; 0 ch sh; 0 ch sh]';
M = diag(0.1 * ones(3, 1));                      % kg m^2, rotors (motor model, plantParams)
Gm = zeros(3, 3);
for k = 1:3
    R = Rh;
    if k == 2, R = R2; elseif k == 3, R = R3; end
    c = R * com(:, k);
    Jv = zeros(3, 3); Jw = zeros(3, 3);
    for j = 1:k
        Jv(:, j) = cross(Z(:, j), O(:, k) + c - O(:, j));
        Jw(:, j) = Z(:, j);
    end
    v = com(:, k);
    Ic = [Io(k, 1) 0 Io(k, 4); 0 Io(k, 2) 0; Io(k, 4) 0 Io(k, 3)] - m(k) * ((v' * v) * eye(3) - v * v');
    M = M + m(k) * (Jv' * Jv) + Jw' * (R * Ic * R') * Jw;
    Gm = Gm + m(k) * Jv';
end
end
