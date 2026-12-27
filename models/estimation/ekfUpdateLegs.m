function [x, d] = ekfUpdateLegs(x, s, E, d)
%EKFUPDATELEGS Leg-kinematics update: each foot's position relative to the
%   IMU from the encoders, y_i = fk_i(q) - C'(r_i - p), with H blocks -C' (dp),
%   C'[r_i - p]x (dth), C' (dr_i) (r_i: foot sphere centre, W); R_i = sig_s^2 I + J Sigma_q J'. Stance feet
%   whose normalised innovation exceeds E.gate are treated as slipping: their
%   position variance is raised by E.slip_var (re-anchored) and the update is
%   still used. Covariance P - W W' with W = P H' / L', S = L L' (only the nonzero
%   blocks of H are multiplied), error injection and reset (design doc, Measurement model).
%#codegen
C = x.C;
Bt = zeros(3, 3, 4);                        % H block of dth, transposed
y = zeros(12, 1);
R = zeros(12, 12);
P = x.P;
for i = 1:4
    rows = 3*i-2:3*i;
    k = 9 + rows;
    qi = s.q(rows);
    J = legJac(qi, i);
    dr = x.r(:, i) - x.p;
    Bt(:, :, i) = (C' * skew(dr))';
    Ri = E.sig_s^2 * eye(3) + E.enc^2 * (J * J');
    yi = legFK(qi, i) - E.p_BI - C' * dr;
    PHi = (P(:, k) - P(:, 1:3)) * C + P(:, 7:9) * Bt(:, :, i);
    Si = C' * (PHi(k, :) - PHi(1:3, :)) + Bt(:, :, i)' * PHi(7:9, :) + Ri;
    d.nis(i) = yi' * (Si \ yi);
    if x.contact(i) && d.nis(i) > E.gate
        % slipping foot: re-anchor it (inflate its position variance) and
        % still use it. Dropping the update instead biases the filter, since
        % only the large, one-sided innovations of touchdown impacts are cut
        % (60 s replay: gyro z bias 2x off, 8.5 deg yaw drift).
        d.slip(i) = true;
        for a = 1:3, P(k(a), k(a)) = P(k(a), k(a)) + E.slip_var; end
    end
    y(rows) = yi;
    R(rows, rows) = Ri;
end
W = zeros(27, 12);                          % P H'
S = R;
for i = 1:4
    k = 9 + (3*i-2:3*i);
    W(:, 3*i-2:3*i) = (P(:, k) - P(:, 1:3)) * C + P(:, 7:9) * Bt(:, :, i);
end
for i = 1:4
    rows = 3*i-2:3*i;
    k = 9 + rows;
    S(rows, :) = S(rows, :) + C' * (W(k, :) - W(1:3, :)) + Bt(:, :, i)' * W(7:9, :);
end
% S = L L' (lower), z = L \ y, W <- P H' / L'
z = y;
for j = 1:12
    for m = 1:j - 1
        for i = j:12, S(i, j) = S(i, j) - S(i, m) * S(j, m); end
        z(j) = z(j) - S(j, m) * z(m);
        for i = 1:27, W(i, j) = W(i, j) - W(i, m) * S(j, m); end
    end
    l = sqrt(S(j, j));
    for i = j:12, S(i, j) = S(i, j) / l; end
    z(j) = z(j) / l;
    for i = 1:27, W(i, j) = W(i, j) / l; end
end
dx = W * z;
for c = 1:27
    for m = 1:12
        w = W(c, m);
        for r = 1:27, P(r, c) = P(r, c) - W(r, m) * w; end
    end
end
% inject the error and reset it
x.p = x.p + dx(1:3);
x.v = x.v + dx(4:6);
th = dx(7:9);
x.C = expSO3(th) * x.C;
x.r = x.r + reshape(dx(10:21), 3, 4);
x.ba = x.ba + dx(22:24);
x.bg = x.bg + dx(25:27);
G = eye(3) - 0.5 * skew(th);
P(7:9, :) = G * P(7:9, :);
P(:, 7:9) = P(:, 7:9) * G';
x.P = 0.5 * (P + P');
end
