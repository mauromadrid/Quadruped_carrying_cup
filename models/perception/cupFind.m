function [obj, s] = cupFind(s, wd, est, obj, P)
%CUPFIND Cup and pedestal from the wrist depth image (CUP-08).
%   The wrist camera pose comes from the estimated TCP pose (est.p_tcp,
%   est.q_tcp) and the camera mount P.wrist. Every pixel with a return is
%   turned into a point in W; those further than P.near from the middle of the
%   pedestal's search area are dropped (the paddle stands 0.39 m beside it). The cup is the small group of points at the top
%   of what the camera sees: the points within P.cup_band of the highest
%   point, if they spread less than P.cup_span (the pedestal top is wider).
%   Its centre is the mean of the points within P.top_band of the top (the
%   water surface and rim, seen from above); its grip point lies
%   P.cup_height - P.grip_height below the top. The pedestal top is
%   P.cup_height below the cup top, and a cup needs at least P.n_ring points of
%   it around it (rejects the edge of the pedestal top itself). Detections are averaged over frames
%   (running mean with P.n_avg frames); seen once P.n_min frames agree.
%   A cup that should be in the middle of the image but is not found in P.n_lost
%   frames in a row is no longer seen (its last position stays in obj.p).
%   s: from cupFindInit.
%#codegen
H = size(wd.depth, 1); W = size(wd.depth, 2);
Rg = quatToR(est.q_tcp);
pS = est.p_tcp(:) + Rg * P.wrist.xyz(:);
RS = Rg * [0 0 1; -1 0 0; 0 -1 0];
fx = (W / 2) / tan(P.wrist.hfov / 2);
fy = (H / 2) / tan(P.wrist.vfov / 2);
n = 0;
pts = zeros(3, H * W);
for v = 1:2:H
    for u = 1:2:W
        d = double(wd.depth(v, u));
        if d > 0
            n = n + 1;
            pts(:, n) = pS + RS * [(u - 0.5 - W / 2) / fx * d; (v - 0.5 - H / 2) / fy * d; d];
        end
    end
end
found = false;
c = zeros(3, 1);
if n > 20
    X = pts(:, 1:n);
    X = X(:, X(3, :) > P.z_floor & (X(1, :) - P.spot(1)).^2 + (X(2, :) - P.spot(2)).^2 < P.near^2);
    if size(X, 2) > 10
        zt = max(X(3, :));
        C = X(:, X(3, :) > zt - P.cup_band);
        T = X(:, X(3, :) > zt - P.top_band);
        span = max(max(C(1:2, :), [], 2) - min(C(1:2, :), [], 2));
        if size(T, 2) >= P.n_top && span < P.cup_span
            % centre: across the view, the mean of the top points; along it, the
            % far rim minus the radius (the near rim mixes with the cup wall)
            m = [mean(T(1, :)); mean(T(2, :))];
            v = m - pS(1:2); v = v / max(norm(v), 1e-6);
            far = max(v' * T(1:2, :));
            c2 = m + (far - P.cup_r - v' * m) * v;
            c = [c2; zt - (P.cup_height - P.grip_height)];
            % support: around the cup, points one cup height lower (the
            % pedestal top); the edge of a wider top has none (floor below)
            dr = sqrt((X(1, :) - c2(1)).^2 + (X(2, :) - c2(2)).^2);
            ring = dr > P.cup_r + P.ring_in & dr < P.cup_r + P.ring_out & ...
                abs(X(3, :) - (zt - P.cup_height)) < P.ring_tol;
            found = sum(ring) >= P.n_ring;
        end
    end
end
if found
    s.miss = 0;
    if s.n > 0 && norm(c - s.p) > P.jump
        % somewhere else: a rival track, which takes over once it has more frames. One wrong
        % sighting (the cup cut off by the image edge, hand 11 cm away) wiped a track of 10
        % frames that was right to 4 mm (mission, EKF seed 20)
        if s.nr > 0 && norm(c - s.pr) > P.jump, s.nr = 0; end
        s.nr = s.nr + 1;
        s.pr = s.pr + (c - s.pr) / s.nr;
        if s.nr > s.n
            s.n = min(s.nr, P.n_avg); s.p = s.pr; s.nr = 0;
        end
    else
        s.n = min(s.n + 1, P.n_avg);
        s.p = s.p + (c - s.p) / s.n;
        s.nr = 0;
    end
end
if ~found && s.n > 0
    e = RS' * (s.p - pS);                       % where it should be, optical frame
    if e(3) > P.near_lost && abs(e(1)) < 0.6 * e(3) * tan(P.wrist.hfov / 2) && abs(e(2)) < 0.6 * e(3) * tan(P.wrist.vfov / 2)
        s.miss = s.miss + 1;
        if s.miss >= P.n_lost, s.n = 0; s.nr = 0; s.miss = 0; end
    end
end
obj.p(:, 1) = s.p;
obj.q(:, 1) = [1; 0; 0; 0];
obj.seen(1) = s.n >= P.n_min;
obj.confidence(1) = s.n / P.n_avg;
obj.p(:, 3) = s.p - [0; 0; P.grip_height];
obj.q(:, 3) = [1; 0; 0; 0];
obj.seen(3) = obj.seen(1);
obj.confidence(3) = obj.confidence(1);
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end