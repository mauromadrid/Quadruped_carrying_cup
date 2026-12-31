function x = ekfPredict(x, s, E)
%EKFPREDICT EKF prediction over one TS_CTRL step: strapdown integration of
%   p, v, C with the bias-corrected IMU, and covariance propagation with
%   Phi = I + F dt + (F dt)^2/2, Q_d = Phi Q_c Phi' dt (design doc, Process model),
%   on the nonzero blocks of Phi only (three block rows; the rest is identity).
%   Feet (sphere centres): a stance foot rolls without slipping, so its centre
%   moves at w_shank x (rf e_z), w_shank = C (w + w_leg(q, qd)) (W); this is
%   about 5 mm per trot stance, a 5 % odometry drift if left out. Its small
%   dependence on dth and the gyro bias is left out of F. Random walk on top:
%   E.foot_rw_stance in contact, up to E.foot_rw_light more below the load E.f_full, E.foot_rw_swing in swing or while the foot
%   slides (footSlipping).
%#codegen
dt = E.dt;
stance = x.contact & ~footSlipping(x, s, E);
a = s.imu_acc - x.ba;
w = s.imu_gyro - x.bg;
C = x.C;
Ca = C * a;
g = [0; 0; -E.g];
x.p = x.p + x.v * dt + 0.5 * (Ca + g) * dt^2;
x.v = x.v + (Ca + g) * dt;
x.C = C * expSO3(w * dt);
for i = 1:4
    if stance(i)
        k = 3*i-2:3*i;
        q = s.q(k); qd = s.qd(k);
        c1 = cos(q(1)); s1 = sin(q(1));
        wl = [qd(1); c1 * (qd(2) + qd(3)); s1 * (qd(2) + qd(3))];   % shank rate, base frame
        x.r(:, i) = x.r(:, i) + cross(C * (w + wl), [0; 0; E.r_foot]) * dt;
    end
end
qn = zeros(27, 1);
qn(4:6) = E.acc_nd^2;
qn(7:9) = E.gyro_nd^2;
for i = 1:4
    if stance(i)
        light = min(max(1 - s.foot_force(i) / E.f_full, 0), 1);     % a foot with little load may slide slowly (level, its height still counts)
        qn(9 + (3*i-2:3*i)) = [(E.foot_rw_stance + E.foot_rw_light * light)^2 * [1; 1]; E.foot_rw_stance^2];
    else
        qn(9 + (3*i-2:3*i)) = E.foot_rw_swing^2;
    end
end
qn(22:24) = E.acc_rw^2;
qn(25:27) = E.gyro_rw^2;
% P <- Phi (P + Q_c dt) Phi'. F: dp <- dv; dv <- dth (A), dba (-C); dth <- dbg (-C)
A = -skew(Ca) * dt;
D = -C * dt;
P = x.P;
for i = 1:27, P(i, i) = P(i, i) + qn(i) * dt; end
P = phiRows(P, A, D, dt);
x.P = phiRows(P', A, D, dt);              % (Phi (Phi P)') = Phi P Phi'
x.P = 0.5 * (x.P + x.P');
end


function M = phiRows(M, A, D, dt)
% Phi * M. Top row first: every row only needs rows that have not changed yet.
A2 = 0.5 * dt * A; D2 = 0.5 * dt * D; AD = 0.5 * A * D;
for c = 1:27
    v = M(4:6, c); th = M(7:9, c); ba = M(22:24, c); bg = M(25:27, c);
    for r = 1:3
        M(r, c) = M(r, c) + dt * v(r) + A2(r, 1) * th(1) + A2(r, 2) * th(2) + A2(r, 3) * th(3) ...
            + D2(r, 1) * ba(1) + D2(r, 2) * ba(2) + D2(r, 3) * ba(3);
        M(3 + r, c) = v(r) + A(r, 1) * th(1) + A(r, 2) * th(2) + A(r, 3) * th(3) ...
            + D(r, 1) * ba(1) + D(r, 2) * ba(2) + D(r, 3) * ba(3) ...
            + AD(r, 1) * bg(1) + AD(r, 2) * bg(2) + AD(r, 3) * bg(3);
        M(6 + r, c) = th(r) + D(r, 1) * bg(1) + D(r, 2) * bg(2) + D(r, 3) * bg(3);
    end
end
end
