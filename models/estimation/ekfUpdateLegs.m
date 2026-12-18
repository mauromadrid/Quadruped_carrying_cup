function [x, d] = ekfUpdateLegs(x, s, E, d)
%EKFUPDATELEGS Leg-kinematics update: each foot's position relative to the
%   IMU from the encoders, y_i = fk_i(q) - C'(r_i - p), with H blocks -C' (dp),
%   C'[r_i - p]x (dth), C' (dr_i) (r_i: foot sphere centre, W); R_i = sig_s^2 I + J Sigma_q J'. Stance feet
%   whose normalised innovation exceeds E.gate are treated as slipping: their
%   position variance is raised by E.slip_var (re-anchored) and the update is
%   still used. Joseph-form covariance, error injection
%   and reset (design doc, Measurement model).
%#codegen
C = x.C;
H = zeros(12, 27);
y = zeros(12, 1);
R = eye(12);
for i = 1:4
    qi = s.q(3*i-2:3*i);
    fk = legFK(qi, i) - E.p_BI;
    J = legJac(qi, i);
    dr = x.r(:, i) - x.p;
    Hi = zeros(3, 27);
    Hi(:, 1:3) = -C';
    Hi(:, 7:9) = C' * skew(dr);
    Hi(:, 9 + (3*i-2:3*i)) = C';
    Ri = E.sig_s^2 * eye(3) + E.enc^2 * (J * J');
    yi = fk - C' * dr;
    Si = Hi * x.P * Hi' + Ri;
    d.nis(i) = yi' * (Si \ yi);
    rows = 3*i-2:3*i;
    if x.contact(i) && d.nis(i) > E.gate
        % slipping foot: re-anchor it (inflate its position variance) and
        % still use it. Dropping the update instead biases the filter, since
        % only the large, one-sided innovations of touchdown impacts are cut
        % (60 s replay: gyro z bias 2x off, 8.5 deg yaw drift).
        d.slip(i) = true;
        k = 9 + rows;
        x.P(k, k) = x.P(k, k) + E.slip_var * eye(3);
    end
    H(rows, :) = Hi;
    y(rows) = yi;
    R(rows, rows) = Ri;
end
S = H * x.P * H' + R;
K = (x.P * H') / S;
dx = K * y;
IKH = eye(27) - K * H;
P = IKH * x.P * IKH' + K * R * K';
% inject the error and reset it
x.p = x.p + dx(1:3);
x.v = x.v + dx(4:6);
th = dx(7:9);
x.C = expSO3(th) * x.C;
x.r = x.r + reshape(dx(10:21), 3, 4);
x.ba = x.ba + dx(22:24);
x.bg = x.bg + dx(25:27);
G = eye(27);
G(7:9, 7:9) = eye(3) - 0.5 * skew(th);
P = G * P * G';
x.P = 0.5 * (P + P');
end
