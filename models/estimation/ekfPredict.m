function x = ekfPredict(x, s, E)
%EKFPREDICT EKF prediction over one TS_CTRL step: strapdown integration of
%   p, v, C with the bias-corrected IMU, and covariance propagation with
%   Phi = I + F dt + (F dt)^2/2, Q_d = Phi Q_c Phi' dt (design doc, Process model).
%   Feet (sphere centres): a stance foot rolls without slipping, so its centre
%   moves at w_shank x (rf e_z), w_shank = C (w + w_leg(q, qd)) (W); this is
%   about 5 mm per trot stance, a 5 % odometry drift if left out. Its small
%   dependence on dth and the gyro bias is left out of F. Random walk on top:
%   E.foot_rw_stance in contact, E.foot_rw_swing in swing or while the foot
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
F = zeros(27);
F(1:3, 4:6) = eye(3);
F(4:6, 7:9) = -skew(Ca);
F(4:6, 22:24) = -C;
F(7:9, 25:27) = -C;
Fd = F * dt;
Phi = eye(27) + Fd + 0.5 * (Fd * Fd);
qn = zeros(27, 1);
qn(4:6) = E.acc_nd^2;
qn(7:9) = E.gyro_nd^2;
for i = 1:4
    if stance(i)
        qn(9 + (3*i-2:3*i)) = E.foot_rw_stance^2;
    else
        qn(9 + (3*i-2:3*i)) = E.foot_rw_swing^2;
    end
end
qn(22:24) = E.acc_rw^2;
qn(25:27) = E.gyro_rw^2;
P = Phi * x.P * Phi' + Phi * diag(qn) * Phi' * dt;
x.P = 0.5 * (P + P');
end
