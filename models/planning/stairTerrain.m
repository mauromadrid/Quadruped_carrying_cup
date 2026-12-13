function [z, xyOut] = stairTerrain(xy, st, mNos, mRis, bias, zFlat)
%STAIRTERRAIN Ground height and a safe foothold from the stair model (SCN-07).
%   [z, xySafe] = stairTerrain(xy, st, mNos, mRis): xy point (W), st
%   StairModelBus. z = ground height at xy: bottom landing height plus every
%   riser whose nosing line lies behind xy along the ascent direction.
%   xySafe = xy moved along the ascent direction to the nearest point at
%   least mNos past a nosing and mRis short of the next riser face (treads,
%   bottom and top landings); z is then the height at xySafe.
%   bias (m, signed along the ascent direction, default 0): the safe zone is
%   chosen as nearest to xy + bias, so a walking robot prefers the tread in
%   its direction of travel when the foothold falls between two.
%   No stairs detected: z = zFlat (default 0), xySafe = xy.
%#codegen
xyOut = xy(:);
if nargin < 6
    zFlat = 0;
end
z = zFlat;
if ~st.detected || st.n_steps < 1
    return
end
u = st.direction(:);
n = double(st.n_steps);
a = xyOut' * u;
aN = zeros(n, 1);
for k = 1:n
    aN(k) = 0.5 * (st.nosing(1:2, 1, k) + st.nosing(1:2, 2, k))' * u;
end
if nargin < 5
    bias = 0;
end
if nargout > 1
    best = a; dBest = inf;
    for j = 0:n
        lo = -inf; hi = inf;
        if j >= 1, lo = aN(j) + mNos; end
        if j < n, hi = aN(j + 1) - mRis; end
        if lo <= hi
            c = min(max(a, lo), hi);
        else
            c = (lo + hi) / 2;               % tread shorter than the margins: its middle
        end
        if abs(c - a - bias) < dBest
            dBest = abs(c - a - bias); best = c;
        end
    end
    xyOut = xyOut + (best - a) * u;
    a = best;
end
z = st.landing_z(1);
for k = 1:n
    if a >= aN(k)
        z = z + st.riser_h(k);
    end
end
end
