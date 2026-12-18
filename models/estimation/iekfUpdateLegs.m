function [x, d] = iekfUpdateLegs(x, s, E, d)
%IEKFUPDATELEGS Invariant EKF leg-kinematics update. The measurement
%   y_i = fk_i(q) = C'(r_i - p) is a left-invariant observation, so with the
%   right-invariant error the innovation z_i = C_hat y_i - (r_hat_i - p_hat)
%   has a constant Jacobian: z_i = xi_p - xi_di (H blocks I and -I), with
%   noise C_hat R_i C_hat'. Correction X_hat <- exp(-K z) X_hat on SE_6(3),
%   biases b_hat <- b_hat - K_b z. Slip gate as ekfUpdateLegs.
%#codegen
C = x.C;
H = zeros(12, 27);
z = zeros(12, 1);
N = eye(12);
for i = 1:4
    qi = s.q(3*i-2:3*i);
    fk = legFK(qi, i) - E.p_BI;
    J = legJac(qi, i);
    rows = 3*i-2:3*i;
    Hi = zeros(3, 27);
    Hi(:, 7:9) = eye(3);
    Hi(:, 9 + rows) = -eye(3);
    Ni = C * (E.sig_s^2 * eye(3) + E.enc^2 * (J * J')) * C';
    zi = C * fk - (x.r(:, i) - x.p);
    Si = Hi * x.P * Hi' + Ni;
    d.nis(i) = zi' * (Si \ zi);
    if x.contact(i) && d.nis(i) > E.gate
        d.slip(i) = true;                        % re-anchor the foot, keep the update
        k = 9 + rows;
        x.P(k, k) = x.P(k, k) + E.slip_var * eye(3);
    end
    H(rows, :) = Hi;
    z(rows) = zi;
    N(rows, rows) = Ni;
end
S = H * x.P * H' + N;
K = (x.P * H') / S;
dx = K * z;
IKH = eye(27) - K * H;
P = IKH * x.P * IKH' + K * N * K';
x.P = 0.5 * (P + P');
% X <- exp(-dx) X on SE_6(3)
phi = -dx(1:3);
R = expSO3(phi);
Jl = leftJacSO3(phi);
x.C = R * x.C;
x.v = R * x.v + Jl * (-dx(4:6));
x.p = R * x.p + Jl * (-dx(7:9));
for i = 1:4
    k = 9 + (3*i-2:3*i);
    x.r(:, i) = R * x.r(:, i) + Jl * (-dx(k));
end
x.bg = x.bg - dx(22:24);
x.ba = x.ba - dx(25:27);
end

function J = leftJacSO3(phi)
t = norm(phi);
S = skew(phi);
if t < 1e-8
    J = eye(3) + 0.5 * S;
else
    J = eye(3) + (1 - cos(t)) / t^2 * S + (t - sin(t)) / t^3 * (S * S);
end
end