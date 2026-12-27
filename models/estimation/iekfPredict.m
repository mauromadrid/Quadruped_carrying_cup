function x = iekfPredict(x, s, E)
%IEKFPREDICT Invariant EKF prediction over one TS_CTRL step (right-invariant
%   error on SE_6(3), after Hartley et al. 2020). The nominal state and its
%   integration are those of ekfPredict (same physics, rolling feet
%   included); only the error definition and so the covariance differ.
%   Error xi = [xi_R xi_v xi_p xi_d1..xi_d4 zeta_g zeta_a] (27), with
%   X_hat = exp(xi) X (X = [C v p r_1..r_4] in SE_6(3)) and zeta = b_hat - b.
%   Without the biases the error dynamics A do not depend on the estimate,
%   which is what keeps the unobservable directions (position, yaw) from
%   gaining false information. The bias columns (the imperfect InEKF) do.
%#codegen
dt = E.dt;
C = x.C;
v = x.v; p = x.p; r = x.r;
g = [0; 0; -E.g];
A = zeros(27);
A(1:3, 22:24) = -C;
A(4:6, 1:3) = skew(g);
A(4:6, 22:24) = -skew(v) * C;
A(4:6, 25:27) = -C;
A(7:9, 4:6) = eye(3);
A(7:9, 22:24) = -skew(p) * C;
for i = 1:4
    k = 9 + (3*i-2:3*i);
    A(k, 22:24) = -skew(r(:, i)) * C;
end
% process noise: L w with w = [w_g w_a w_d1..4 w_bg w_ba]
L = zeros(27, 24);
L(1:3, 1:3) = C;
L(4:6, 1:3) = skew(v) * C;   L(4:6, 4:6) = C;
L(7:9, 1:3) = skew(p) * C;
for i = 1:4
    k = 9 + (3*i-2:3*i);
    L(k, 1:3) = skew(r(:, i)) * C;
    L(k, 6 + (3*i-2:3*i)) = -eye(3);
end
L(22:24, 19:21) = -eye(3);
L(25:27, 22:24) = -eye(3);
qn = zeros(24, 1);
qn(1:3) = E.gyro_nd^2;
qn(4:6) = E.acc_nd^2;
stance = x.contact & ~footSlipping(x, s, E);
for i = 1:4
    if stance(i)
        qn(6 + (3*i-2:3*i)) = E.foot_rw_stance^2;
    else
        qn(6 + (3*i-2:3*i)) = E.foot_rw_swing^2;
    end
end
qn(19:21) = E.gyro_rw^2;
qn(22:24) = E.acc_rw^2;
Ad = A * dt;
Phi = eye(27) + Ad + 0.5 * (Ad * Ad);
Qd = Phi * (L * diag(qn) * L') * Phi' * dt;
P = Phi * x.P * Phi' + Qd;
x.P = 0.5 * (P + P');
% nominal state (as ekfPredict)
xn = x;
xn.P = zeros(27);
xn = ekfPredict(xn, s, E);
x.p = xn.p; x.v = xn.v; x.C = xn.C; x.r = xn.r;
end