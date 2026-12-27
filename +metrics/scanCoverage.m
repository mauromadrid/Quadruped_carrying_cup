function r = scanCoverage(map, pCentre, env, opts)
%SCANCOVERAGE SCN-01/02 ground coverage of an elevation map after a scan.
%   r = metrics.scanCoverage(map, pCentre, env) with map one ElevationMapBus
%   sample (fields origin, res, observed; height(i,j) at x = origin(1) +
%   (i-1)*res, y = origin(2) + (j-1)*res), pCentre [x y z] the true base
%   position during the scan (run.gt) and env the scenario terrain
%   (envGeometry struct).
%   r.ring  SCN-01: observed / visible ground cells 0.5 to 4 m from the body
%           (ring changed from 5 to 4 m, decision log 2026-12-12)
%           centre. Cells hidden from the body centre by the environment are
%           left out; cells hidden by the robot itself count as missed.
%   r.near  SCN-02: same, from the robot footprint + 0.1 m to + 0.5 m.
%   r.nRing / r.nNear  number of visible cells in each ring.
%   r.pass.scn01 / scn02  (>= 95 % / >= 80 %), r.should (98 % / 90 %).
arguments
    map (1,1) struct
    pCentre (1,3) double
    env (1,1) struct
    opts.Footprint (1,4) double = [-0.40 0.43 -0.24 0.24]   % base frame x0 x1 y0 y1 (feet + trunk)
    opts.Yaw (1,1) double = 0
    opts.RingMax (1,1) double = 4               % m, SCN-01 outer radius
end
n = size(map.observed, 1);
[ix, iy] = ndgrid(1:n, 1:n);
x = map.origin(1) + (ix - 1) * map.res;
y = map.origin(2) + (iy - 1) * map.res;
dx = x - pCentre(1); dy = y - pCentre(2);
d = hypot(dx, dy);
c = cos(opts.Yaw); s = sin(opts.Yaw);
bx = c * dx + s * dy; by = -s * dx + c * dy;
f = opts.Footprint;
ex = max(max(f(1) - bx, bx - f(2)), 0);
ey = max(max(f(3) - by, by - f(4)), 0);
dfoot = hypot(ex, ey);
vis = visibleFromCentre(x, y, pCentre, env);
ring = d >= 0.5 & d <= opts.RingMax & vis;
near = dfoot >= 0.1 & dfoot <= 0.5 & vis;
obs = logical(map.observed);
r.ring = nnz(obs & ring) / max(nnz(ring), 1);
r.near = nnz(obs & near) / max(nnz(near), 1);
r.nRing = nnz(ring); r.nNear = nnz(near);
r.pass.scn01 = r.ring >= 0.95;
r.pass.scn02 = r.near >= 0.80;
r.should.scn01 = r.ring >= 0.98;
r.should.scn02 = r.near >= 0.90;
end

function vis = visibleFromCentre(x, y, p, env)
% Cell top visible from the body centre: no terrain brick in between.
vis = true(size(x));
z = terrainTop(x, y, env);
o = p(:)';
for b = 2:size(env.pos, 1)              % brick 1 is the floor slab
    if env.pos(b, 3) < -10, continue, end
    lo = env.pos(b, :) - env.size(b, :) / 2;
    hi = env.pos(b, :) + env.size(b, :) / 2;
    D = [x(:) - o(1), y(:) - o(2), z(:) + 0.01 - o(3)];
    [t0, t1] = slab(o, D, lo, hi);
    blocked = t1 >= t0 & t0 > 1e-6 & t0 < 0.999;
    vis(blocked) = false;
end
end

function z = terrainTop(x, y, env)
z = zeros(size(x));
for b = 1:numel(env.top)
    in = x >= env.x0(b) & x <= env.x1(b) & y >= env.y0(b) & y <= env.y1(b);
    z(in) = max(z(in), env.top(b));
end
end

function [tmin, tmax] = slab(o, d, lo, hi)
nr = size(d, 1);
tmin = -inf(nr, 1); tmax = inf(nr, 1);
for a = 1:3
    t1 = (lo(a) - o(a)) ./ d(:, a);
    t2 = (hi(a) - o(a)) ./ d(:, a);
    tmin = max(tmin, min(t1, t2));
    tmax = min(tmax, max(t1, t2));
end
end