function [pts, n] = plantLidar(pS, RS, frame, E, seg, box, L)
%PLANTLIDAR One frame of a hemispherical lidar (Unitree L2 class) by ray casting.
%   pS [3x1], RS [3x3]: sensor position and orientation (sensor -> W).
%   frame: frame counter; the scan pattern shifts every frame, like the
%          non-repetitive pattern of the real sensor.
%   E: terrain bricks (E.pos centres, E.size, W), axis aligned.
%   seg [k x 7]: own-body capsules [a(3) b(3) radius] in W (legs, arm).
%   box: own trunk, struct c (centre), R, h (half sizes), W.
%   L: L.n_az, L.n_pol, L.fov_pol (half-angle from the sensor z axis),
%      L.r_min (blind zone), L.r_max, L.nmax.
%   pts [n x 3] single, valid points in the sensor frame (at most nmax).
%   A ray that first hits the robot itself returns that point (the map must
%   filter it), so self occlusion costs coverage as in SCN-01.
%#codegen
nr = L.n_az * L.n_pol;
% Non-repetitive pattern: a low-discrepancy (R2) sequence that continues
% from frame to frame, so the dome fills up over time like the real L2.
a1 = 0.7548776662466927;            % 1/plastic number
a2 = 0.5698402909980532;            % 1/plastic number^2
j = frame * nr + (0:nr - 1)';
az = 2 * pi * mod(0.5 + a1 * j, 1);
% equal-area spacing in the polar angle
c0 = cos(L.fov_pol);
cp = 1 - mod(0.5 + a2 * j, 1) * (1 - c0);
sp = sqrt(max(1 - cp .^ 2, 0));
dS = [sp .* cos(az), sp .* sin(az), cp];         % nr x 3, sensor frame
dW = dS * RS';                                    % W
tBest = L.r_max * ones(nr, 1);
% terrain bricks (slab test)
for b = 1:size(E.pos, 1)
    lo = E.pos(b, :) - E.size(b, :) / 2;
    hi = E.pos(b, :) + E.size(b, :) / 2;
    tb = slab(pS(:)', dW, lo, hi);
    tBest = min(tBest, tb);
end
% own trunk (oriented box: test in the box frame)
o = (pS(:) - box.c(:))' * box.R;
dB = dW * box.R;
tb = slab(o, dB, -box.h(:)', box.h(:)');
tBest = min(tBest, tb);
% own legs and arm (capsules approximated by their axis, ray-segment distance)
for k = 1:size(seg, 1)
    tb = capsule(pS(:)', dW, seg(k, 1:3), seg(k, 4:6), seg(k, 7));
    tBest = min(tBest, tb);
end
ok = tBest < L.r_max & tBest > L.r_min;
n = min(nnz(ok), L.nmax);
idx = find(ok);
idx = idx(1:n);
% range noise: Unitree L2 accuracy +-2 cm, taken as sigma = L.sigma (assumed)
pts = single(dS(idx, :) .* (tBest(idx) + L.sigma * randn(n, 1)));
end

function t = slab(o, d, lo, hi)
% Entry distance of rays o + t d into the box [lo, hi]; inf if missed or behind.
nr = size(d, 1);
tmin = zeros(nr, 1);
tmax = inf(nr, 1);
for a = 1:3
    da = d(:, a);
    inv = 1 ./ da;
    t1 = (lo(a) - o(a)) .* inv;
    t2 = (hi(a) - o(a)) .* inv;
    par = abs(da) < 1e-12;
    out = par & (o(a) < lo(a) | o(a) > hi(a));
    t1(par) = -inf; t2(par) = inf;
    tmin = max(tmin, min(t1, t2));
    tmax = min(tmax, max(t1, t2));
    tmax(out) = -inf;
end
t = inf(nr, 1);
hit = tmax >= tmin & tmax > 0;
t(hit) = tmin(hit);
inside = hit & tmin <= 0;
t(inside) = inf;                      % sensor inside the box: ignore it
end

function t = capsule(o, d, a, b, r)
% First hit of rays with a capsule (segment a-b, radius r), approximated by
% the closest approach of the ray to the segment.
ab = b - a;
L2 = max(ab * ab', 1e-12);
w0 = o - a;
dd = d * ab';                         % nr x 1
wd = d * w0';
wab = w0 * ab';
den = L2 - dd .^ 2;
s = min(max((wab - dd .* wd) ./ max(den, 1e-12), 0), 1);
tc = max(dd .* s - wd, 0);            % along-ray distance of the closest point
c = a + s * ab;                       % nr x 3
pr = o + tc .* d;
dist = sqrt(sum((pr - c) .^ 2, 2));
t = inf(size(d, 1), 1);
hit = dist < r & tc > 0;
t(hit) = max(tc(hit) - sqrt(max(r ^ 2 - dist(hit) .^ 2, 0)), 1e-3);
end