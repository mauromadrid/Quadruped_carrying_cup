function r = mapAccuracy(map, pCentre, env, opts)
%MAPACCURACY SCN-04 elevation map RMSE on the stair treads within 3 m.
%   r = metrics.mapAccuracy(map, pCentre, env): observed cells whose centre
%   lies on a tread (a stair brick top, at least Margin from its riser
%   edges) and within Range of pCentre; error = map height - true tread top.
%   r.rmse (m), r.n cells, r.maxErr, r.bias, r.err/r.cells (per cell), r.pass.must (<= 3 cm), r.should (<= 1.5 cm).
arguments
    map (1,1) struct
    pCentre (1,3) double
    env (1,1) struct
    opts.Range (1,1) double = 3
    opts.Margin (1,1) double = 0.05
end
n = size(map.observed, 1);
[ix, iy] = ndgrid(1:n, 1:n);
x = map.origin(1) + (ix - 1) * map.res;
y = map.origin(2) + (iy - 1) * map.res;
top = -inf(size(x)); tread = false(size(x));
for b = 2:numel(env.top)
    if ~isfinite(env.top(b)), continue, end
    in = x >= env.x0(b) & x <= env.x1(b) & y >= env.y0(b) & y <= env.y1(b);
    inner = x >= env.x0(b) + opts.Margin & y >= env.y0(b) + opts.Margin & y <= env.y1(b) - opts.Margin;
    higher = in & env.top(b) > top;
    top(higher) = env.top(b);
    tread(higher) = inner(higher);
end
% a cell belongs to a tread only if the next brick's riser is not within the margin
nxt = false(size(x));
for b = 2:numel(env.top)
    if ~isfinite(env.top(b)), continue, end
    nxt = nxt | (abs(x - env.x0(b)) < opts.Margin & y >= env.y0(b) & y <= env.y1(b));
end
sel = tread & ~nxt & logical(map.observed) & hypot(x - pCentre(1), y - pCentre(2)) <= opts.Range;
e = double(map.height(sel)) - top(sel);
r.n = nnz(sel);
r.rmse = sqrt(mean(e .^ 2));
r.maxErr = max(abs(e));
r.bias = mean(e);
r.err = e;                       % per-cell errors (m), for plots
r.cells = [x(sel) y(sel)];
if r.n == 0, r.rmse = NaN; r.maxErr = NaN; r.bias = NaN; end
r.pass.must = r.rmse <= 0.03;
r.should = r.rmse <= 0.015;
end