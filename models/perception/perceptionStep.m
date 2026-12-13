function [map, stairs, objects, ball, s] = perceptionStep(s, lf, lr, est, mission, P)
%PERCEPTIONSTEP One 10 Hz step: lidar points -> world-fixed elevation map and stair model.
%   Points are moved to W with the estimated base pose, points on the robot
%   itself are dropped, and each 5 cm cell keeps the mean of the points in its
%   top band (within P.band of the highest surface seen: treads, not risers,
%   and no upward bias from range noise), point count and height variance. The map
%   is centred on the robot's first pose; mission.map_freeze stops updates.
%   map.confidence = observed share of the cells in the P.ring around the robot.
%   stairs = straight staircase fitted to the map (stairFit.m).
%#codegen
n = P.n; res = P.res;
if ~s.init
    s.origin = round(est.p_WB(1:2) / res) * res - (n / 2 - 0.5) * res;
    s.init = true;
end
R = quatToR(est.q_WB);
if ~mission.map_freeze
    s = addFrame(s, lf, P.lid_f, est.p_WB, R, P);
    s = addFrame(s, lr, P.lid_r, est.p_WB, R, P);
end

map = P.tpl.map;
map.origin = s.origin;
map.res = res;
obs = s.cnt > 0;
h = s.top ./ max(s.ntop, 1);
h(~obs) = 0;
map.height = h;
m = s.sum ./ max(s.cnt, 1);
map.variance = max(s.sum2 ./ max(s.cnt, 1) - m .^ 2, 0);
map.observed = obs;
map.foothold_score = footholdScore(h, obs, P);
% confidence: observed share of the ring around the robot
[ix, iy] = ndgrid(1:n, 1:n);
cx = s.origin(1) + (ix - 1) * res - est.p_WB(1);
cy = s.origin(2) + (iy - 1) * res - est.p_WB(2);
d = sqrt(cx .^ 2 + cy .^ 2);
ring = d >= P.ring(1) & d <= P.ring(2);
map.confidence = nnz(obs & ring) / max(nnz(ring), 1);
map.map_id = s.map_id;

stairs = stairFit(s, h, obs, est.p_WB, P);
% a staircase once found does not vanish: when a frame's fit fails (seen from
% the top, the fit was lost for a few frames and the robot walked off the
% landing edge), keep the last model found
persistent held
if isempty(held)
    held = P.tpl.stairs;
end
if stairs.detected
    held = stairs;
elseif held.detected
    stairs = held;
end
objects = P.tpl.objects;
ball = P.tpl.ball;
end

function s = addFrame(s, fr, mnt, pB, R, P)
n = P.n; res = P.res;
[pS, RS] = lidarPose(mnt, pB, R);
np = double(fr.count);
for k = 1:np
    v = double(fr.points(k, :))';
    w = RS * v + pS;
    b = R' * (w - pB(:));
    if b(1) > P.self_box(1, 1) && b(1) < P.self_box(1, 2) && b(2) > P.self_box(2, 1) && ...
            b(2) < P.self_box(2, 2) && b(3) > P.self_box(3, 1) && b(3) < P.self_box(3, 2)
        continue
    end
    if b(3) < P.z_min || b(3) > P.z_max
        continue
    end
    ix = round((w(1) - s.origin(1)) / res) + 1;
    iy = round((w(2) - s.origin(2)) / res) + 1;
    if ix < 1 || iy < 1 || ix > n || iy > n
        continue
    end
    z = single(w(3));
    dr = w - pS;                         % a top surface is only hit by a downward ray:
    if dr(3) > -P.down * norm(dr)        % flatter rays hit risers and walls
        continue
    end
    s = topBand(s, ix, iy, z, P.band);
    s.cnt(ix, iy) = s.cnt(ix, iy) + 1;
    s.sum(ix, iy) = s.sum(ix, iy) + z;
    s.sum2(ix, iy) = s.sum2(ix, iy) + z * z;
end
end

function s = topBand(s, ix, iy, z, band)
% Cell height = mean of the points in its top band. A higher surface needs more
% points than the current band before it takes over, so a few noisy riser
% points at a stair edge do not lift a tread cell.
t = s.top(ix, iy) / max(s.ntop(ix, iy), 1);
if s.ntop(ix, iy) == 0
    s.top(ix, iy) = z; s.ntop(ix, iy) = 1;
elseif abs(z - t) <= band
    s.top(ix, iy) = s.top(ix, iy) + z; s.ntop(ix, iy) = s.ntop(ix, iy) + 1;
elseif z > t + band
    c = s.cand(ix, iy) / max(s.ncand(ix, iy), 1);
    if s.ncand(ix, iy) == 0 || abs(z - c) > band
        s.cand(ix, iy) = z; s.ncand(ix, iy) = 1;
    else
        s.cand(ix, iy) = s.cand(ix, iy) + z; s.ncand(ix, iy) = s.ncand(ix, iy) + 1;
    end
    if s.ncand(ix, iy) > s.ntop(ix, iy)
        s.top(ix, iy) = s.cand(ix, iy); s.ntop(ix, iy) = s.ncand(ix, iy);
        s.cand(ix, iy) = 0; s.ncand(ix, iy) = 0;
    end
end
end

function f = footholdScore(h, obs, P)
% 1 where the 3x3 neighbourhood is observed and flat and no edge is within
% edge_margin cells; 0 elsewhere.
n = size(h, 1);
hi = h; lo = h;
hi(~obs) = -inf; lo(~obs) = inf;
mx = hi; mn = lo; all3 = obs;
for dx = -1:1
    for dy = -1:1
        mx = max(mx, shift(hi, dx, dy, -inf));
        mn = min(mn, shift(lo, dx, dy, inf));
        all3 = all3 & shift(obs, dx, dy, false);
    end
end
spread = mx - mn;
edge = all3 & spread > P.edge;
near = edge;
for k = 1:P.edge_margin
    e2 = near;
    for dx = -1:1
        for dy = -1:1
            e2 = e2 | shift(near, dx, dy, false);
        end
    end
    near = e2;
end
f = single(all3 & spread <= P.rough_ok & ~near);
f(1, :) = 0; f(n, :) = 0; f(:, 1) = 0; f(:, n) = 0;
end

function B = shift(A, dx, dy, fill)
B = A;
B(:) = fill;
n = size(A, 1);
xs = max(1, 1 + dx):min(n, n + dx);
ys = max(1, 1 + dy):min(n, n + dy);
B(xs - dx, ys - dy) = A(xs, ys);
end

function R = quatToR(qt)
q = qt(:) / norm(qt);
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y^2 + z^2), 2*(x*y - w*z),     2*(x*z + w*y)
     2*(x*y + w*z),     1 - 2*(x^2 + z^2), 2*(y*z - w*x)
     2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x^2 + y^2)];
end