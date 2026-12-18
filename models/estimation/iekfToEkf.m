function T = iekfToEkf(x)
%IEKFTOEKF Linear map from the invariant EKF error xi = [xi_R xi_v xi_p xi_d
%   zeta_g zeta_a] (X_hat = exp(xi) X, zeta = b_hat - b) to the EKF error
%   [dp dv dth dr dba dbg] (true - estimate, C = Exp(dth) C_hat), to first
%   order: dth = -xi_R, dv = -xi_v + [v_hat]x xi_R (same for p and r),
%   dba = -zeta_a, dbg = -zeta_g. P_ekf = T P_iekf T'.
%#codegen
T = zeros(27);
I = eye(3);
T(1:3, 1:3) = skew(x.p);   T(1:3, 7:9) = -I;
T(4:6, 1:3) = skew(x.v);   T(4:6, 4:6) = -I;
T(7:9, 1:3) = -I;
for i = 1:4
    k = 9 + (3*i-2:3*i);
    T(k, 1:3) = skew(x.r(:, i));
    T(k, k) = -I;
end
T(22:24, 25:27) = -I;
T(25:27, 22:24) = -I;
end