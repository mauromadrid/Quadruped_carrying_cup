function [obj, s] = paddleFind(s, wd, est, obj, P)
%PADDLEFIND Paddle on its stand from the wrist depth image (before the game).
%   The camera pose comes from the estimated TCP pose, as in cupFind: a position
%   error of the robot moves the paddle and the hand by the same amount, so the
%   hand still meets the handle. The paddle lies flat on its stand: among the
%   points within P.near of the place the mission knows (P.spot), the blade is
%   the disc of radius P.r at the top (P.band), the handle the points that stick
%   out of it. Each point counts with the area it covers on the blade's plane,
%   else the near side of the disc would pull the centre towards the camera.
%   A frame counts only if the disc is seen whole (its area within P.area of the
%   true one), with P.n_handle points of the handle, and the hand has been nearly
%   still (P.v_max m/s, P.w_max rad/s) for P.n_still frames: three frames from the
%   unfolding, still turning arm put the handle 30 mm off (pick-up, L seed 16). The
%   grip point lies P.offset behind the blade centre, toward the handle. Running mean of P.n_avg frames; seen once P.n_min agree, and no
%   longer after P.n_lost frames in a row without it where it should be in view.
%   Writes slot 2 (ObjectId.PADDLE) of obj. s: from paddleFindInit.
%#codegen
H = size(wd.depth, 1); W = size(wd.depth, 2);
Rg = quatToR(est.q_tcp);
pS = est.p_tcp(:) + Rg * P.wrist.xyz(:);
RS = Rg * [0 0 1; -1 0 0; 0 -1 0];
fx = (W / 2) / tan(P.wrist.hfov / 2);
fy = (H / 2) / tan(P.wrist.vfov / 2);
n = 0;
X = zeros(3, H * W); w = zeros(1, H * W);
zt = -inf;
for v = 1:2:H
    for u = 1:2:W
        d = double(wd.depth(v, u));
        if d <= 0, continue, end
        q = pS + RS * [(u - 0.5 - W / 2) / fx * d; (v - 0.5 - H / 2) / fy * d; d];
        if (q(1) - P.spot(1))^2 + (q(2) - P.spot(2))^2 < P.near^2 && abs(q(3) - P.spot(3)) < P.near_z
            n = n + 1;
            X(:, n) = q; w(n) = d^3;
            zt = max(zt, q(3));
        end
    end
end
s.still = (s.still + 1) * double(norm(est.twist_tcp(1:3)) < P.v_max && norm(est.twist_tcp(4:6)) < P.w_max);
found = false;
c = zeros(3, 1); a = s.a;
if n >= P.n_points && pS(3) > zt + 0.05 && s.still >= P.n_still
    w(1:n) = w(1:n) .* (X(3, 1:n) > zt - P.band);           % the blade and the handle, not the stand below
    c = X(:, 1:n) * w(1:n)' / sum(w(1:n));
    for k = 1:10                                            % settle on the disc
        in = w(1:n) .* ((X(1, 1:n) - c(1)).^2 + (X(2, 1:n) - c(2)).^2 < (P.r + P.edge)^2);
        if sum(in) <= 0, break, end
        c = X(:, 1:n) * in' / sum(in);
    end
    r2 = (X(1, 1:n) - c(1)).^2 + (X(2, 1:n) - c(2)).^2;
    disc = sum(w(1:n) .* (r2 < (P.r + P.edge)^2)) * 4 / (fx * fy * (pS(3) - c(3)));    % m^2, 4: every second row and column
    hd = w(1:n) .* (r2 > (P.r + 2 * P.edge)^2);
    if nnz(hd) >= P.n_handle && abs(disc / (pi * P.r^2) - 1) < P.area
        b = c(1:2) - X(1:2, 1:n) * hd' / sum(hd);
        a = [b / max(norm(b), 1e-6); 0];
        found = true;
    end
end
if found
    s.miss = 0;
    if s.n > 0 && norm(c - s.p) > P.jump, s.n = 0; end      % it lies somewhere else now
    s.n = min(s.n + 1, P.n_avg);
    s.p = s.p + (c - s.p) / s.n;
    s.a = s.a + (a - s.a) / s.n;
    s.a = s.a / max(norm(s.a), 1e-6);
elseif s.n > 0
    e = RS' * (s.p - pS);                                   % where the blade should be, optical frame
    if e(3) > P.near_lost && abs(e(1)) < 0.5 * e(3) * tan(P.wrist.hfov / 2) && abs(e(2)) < 0.5 * e(3) * tan(P.wrist.vfov / 2)
        s.miss = s.miss + 1;
        if s.miss >= P.n_lost, s.n = 0; s.miss = 0; end
    end
end
yaw = atan2(s.a(2), s.a(1));
obj.p(:, 2) = s.p - P.offset * s.a;
obj.q(:, 2) = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
obj.seen(2) = s.n >= P.n_min;
obj.confidence(2) = s.n / P.n_avg;
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
