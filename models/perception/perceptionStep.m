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
nRing = 0; nSeen = 0;
for j = 1:n
    cy = s.origin(2) + (j - 1) * res - est.p_WB(2);
    for i = 1:n
        cx = s.origin(1) + (i - 1) * res - est.p_WB(1);
        d = sqrt(cx ^ 2 + cy ^ 2);
        if d >= P.ring(1) && d <= P.ring(2)
            nRing = nRing + 1;
            if obs(i, j), nSeen = nSeen + 1; end
        end
    end
end
map.confidence = nSeen / max(nRing, 1);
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
    [s.top(ix, iy), s.ntop(ix, iy), s.cand(ix, iy), s.ncand(ix, iy)] = ...
        topBand(s.top(ix, iy), s.ntop(ix, iy), s.cand(ix, iy), s.ncand(ix, iy), z, P.band);
    s.cnt(ix, iy) = s.cnt(ix, iy) + 1;
    s.sum(ix, iy) = s.sum(ix, iy) + z;
    s.sum2(ix, iy) = s.sum2(ix, iy) + z * z;
end
end

function [top, ntop, cand, ncand] = topBand(top, ntop, cand, ncand, z, band)
% Cell height = mean of the points in its top band. A higher surface needs more
% points than the current band before it takes over, so a few noisy riser
% points at a stair edge do not lift a tread cell.
% Works on the four numbers of one cell: with the whole map state as argument
% the generated code copied the map for every lidar point.
t = top / max(ntop, 1);
if ntop == 0
    top = z; ntop(1) = 1;
elseif abs(z - t) <= band
    top = top + z; ntop = ntop + 1;
elseif z > t + band
    c = cand / max(ncand, 1);
    if ncand == 0 || abs(z - c) > band
        cand = z; ncand(1) = 1;
    else
        cand = cand + z; ncand = ncand + 1;
    end
    if ncand > ntop
        top = cand; ntop = ncand;
        cand(1) = 0; ncand(1) = 0;
    end
end
end

function f = footholdScore(h, obs, P)
% 1 where the 3x3 neighbourhood is observed and flat and no edge is within
% edge_margin cells; 0 elsewhere.
n = size(h, 1); m = P.edge_margin;
[all3, spread] = cellSpread(h, obs);
f = single(all3 & spread <= P.rough_ok);
for j = 2:n - 1
    for i = 2:n - 1
        if all3(i, j) && spread(i, j) > P.edge
            for c = max(1, j - m):min(n, j + m)
                for r = max(1, i - m):min(n, i + m), f(r, c) = 0; end
            end
        end
    end
end
end

function R = quatToR(qt)
q = qt(:) / norm(qt);
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y^2 + z^2), 2*(x*y - w*z),     2*(x*z + w*y)
     2*(x*y + w*z),     1 - 2*(x^2 + z^2), 2*(y*z - w*x)
     2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x^2 + y^2)];
end