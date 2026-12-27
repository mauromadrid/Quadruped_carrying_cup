function [M, B] = armMass(q, mPay, comPay)
%ARMMASS Z1 joint-space mass matrix (6x6) on a fixed base, without rotors.
%   Link masses, centres and inertias (about the centre, link frame) from
%   robot/b2z1.urdf (b2z1Tree); gripper jaw taken as closed; payload mPay
%   at comPay (gripperStator frame) as a point mass.
%   M = sum m_k Jv_k' Jv_k + Jw_k' R_k I_k R_k' Jw_k.
%   B (6x6): coupling to the base motion. On a moving base the joint torques
%   also carry B * [a; alpha], a = acceleration of the base_link origin minus
%   gravity, alpha = base angular acceleration, both in base axes:
%   B = sum Jv_k' m_k [eye(3), -skew(c_k)] + Jw_k' [0, R_k I_k R_k'].
%#codegen
off = [0.05 0 0.088 + 0.0585; 0 0 0.045; -0.35 0 0; 0.218 0 0.057; 0.07 0 0; 0.0492 0 0]';
ax = [3 2 2 2 3 1];
m = [0.6733 1.1913 0.8394 0.5640 0.3894 0.2888 0.5260 0.2762 mPay];
com = [2.47e-06 -0.000252 0.02317; -0.1101 0.0024 0.001583; 0.1061 -0.005418 0.03476; ...
       0.04367 0.003647 -0.001702; 0.03122 0 0.006463; 0.02416 -0.0001735 -0.001439; ...
       0.051 + 0.04764 -0.0003582 -0.002492; 0.051 + 0.049 + 0.01321 0.004767 0.003805; ...
       0.051 + comPay(1) comPay(2) comPay(3)]';
% [Ixx Iyy Izz Iyz Ixz Ixy] about the centre
In = [0.001283 0.0007193 0.0008394 5e-07 -4e-07 -6e-08; ...
      0.001021 0.02429 0.02466 -2.1e-06 5.13e-06 0.0006236; ...
      0.001081 0.009542 0.008866 -1.332e-05 -0.002081 -8.669e-05; ...
      0.0003158 0.00093 0.0009791 -5.96e-06 4.091e-05 8.13e-05; ...
      0.000176 0.000559 0.0005386 -1.3e-07 5.689e-05 4e-07; ...
      0.0001833 0.0001475 0.0001468 8e-08 5.4e-07 1.22e-06; ...
      0.0003868 0.0006861 0.0006629 2.09e-06 7.662e-05 -3.59e-06; ...
      0.0001772 0.0002679 0.0003573 2.62e-06 -1.786e-05 1.683e-05; ...
      0 0 0 0 0 0]';
T = eye(3); o = zeros(3, 1);
Z = zeros(3, 6); O = zeros(3, 6); Rk = zeros(3, 3, 6);
for k = 1:6
    o = o + T * off(:, k);
    T = T * axisRot(ax(k), q(k));
    Z(:, k) = T(:, ax(k));
    O(:, k) = o;
    Rk(:, :, k) = T;
end
M = zeros(6, 6);
B = zeros(6, 6);
for b = 1:9
    k = min(b, 6);                         % bodies 7-9 ride on link06
    R = Rk(:, :, k);
    c = O(:, k) + R * com(:, b);
    Jv = zeros(3, 6); Jw = zeros(3, 6);
    for j = 1:k
        Jv(:, j) = cross(Z(:, j), c - O(:, j));
        Jw(:, j) = Z(:, j);
    end
    v = In(:, b);
    I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
    IB = R * I * R';
    M = M + m(b) * (Jv' * Jv) + Jw' * IB * Jw;
    S = [0 -c(3) c(2); c(3) 0 -c(1); -c(2) c(1) 0];
    B = B + [m(b) * Jv', Jw' * IB - m(b) * Jv' * S];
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
