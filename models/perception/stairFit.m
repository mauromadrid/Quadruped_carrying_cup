function st = stairFit(s, h, obs, pB, P)
%STAIRFIT Straight staircase from the elevation map (SCN-05).
%   st = stairFit(s, h, obs, pB, P): s mapper state (cell sums), h top-band
%   cell heights, obs observed cells, pB robot position (W), P perception
%   parameters. Fills a StairModelBus struct (P.tpl.stairs).
%   1. Ascent direction u = sum of the height gradients across step edges.
%   2. Levels = peaks of the height histogram of the flat cells near the robot.
%      The stair is the chain of levels through the one nearest the robot
%      whose steps are riser-sized and move forward along u.
%   3. Each riser line: per 5 cm lateral strip, midway between the last cell
%      on the lower level and the first on the upper one. Cells in between
%      (at most S.max_gap) hold riser points and are skipped.
%   Riser k climbs from level k-1 to level k (level 0 = bottom landing);
%   nosing k is the top edge of riser k; tread k lies between nosings k and
%   k+1 (0 for the last riser found).
%#codegen
st = P.tpl.stairs;
n = P.n; res = P.res; S = P.stair;
nMax = numel(st.riser_h);
hd = double(h);

% --- flat cells (3x3 spread) ---------------------------------------------
hi = hd; lo = hd; hi(~obs) = -inf; lo(~obs) = inf;
mx = hi; mn = lo; all3 = obs;
for dx = -1:1
    for dy = -1:1
        mx = max(mx, shiftA(hi, dx, dy, -inf));
        mn = min(mn, shiftA(lo, dx, dy, inf));
        all3 = all3 & shiftA(obs, dx, dy, false);
    end
end
flat = all3 & (mx - mn) <= P.rough_ok;

% --- cell coordinates relative to the robot ------------------------------
[ix, iy] = ndgrid(1:n, 1:n);
cx = s.origin(1) + (ix - 1) * res - pB(1);
cy = s.origin(2) + (iy - 1) * res - pB(2);
near = flat & sqrt(cx .^ 2 + cy .^ 2) <= S.range;

% --- height levels -------------------------------------------------------
nb = numel(S.hist_edges) - 1;
b = floor((hd(near) - S.hist_edges(1)) / S.bin) + 1;
b = b(b >= 1 & b <= nb);
cntH = accumarray(b(:), 1, [nb 1]);
sm = cntH;
sm(2:nb - 1) = (cntH(1:nb - 2) + 2 * cntH(2:nb - 1) + cntH(3:nb)) / 4;
lev = zeros(nMax + 1, 1); nL = 0;
for k = 2:nb - 1
    if sm(k) >= S.min_cells && sm(k) >= sm(k - 1) && sm(k) > sm(k + 1) && nL < nMax + 1
        z = S.hist_edges(1) + (k - 0.5) * S.bin;
        if nL == 0 || z - lev(nL) > S.riser_min
            nL = nL + 1; lev(nL) = z;
        end
    end
end
if nL < 2
    return
end
cen = zeros(2, nL);
for k = 1:nL
    in = near & abs(hd - lev(k)) <= S.tol;
    if ~any(in(:)), continue, end
    lev(k) = mean(hd(in));
    cen(:, k) = [mean(cx(in)); mean(cy(in))];
end

% --- ascent direction ----------------------------------------------------
% From each level to the next riser-sized one up (centroids), then refined
% with the height gradients within 30 deg of it. Gradients alone were
% pulled sideways by the far edge of a landing seen from above.
g = zeros(2, 1);
for k = 2:nL
    dz = lev(k) - lev(k - 1); d = cen(:, k) - cen(:, k - 1);
    if dz >= S.riser_min && dz <= S.riser_max && norm(d) > 1e-6
        g = g + d / norm(d);
    end
end
if norm(g) < 1e-6
    return
end
u = g / norm(g);
gx = (shiftA(hd, 1, 0, 0) - shiftA(hd, -1, 0, 0)) / 2;
gy = (shiftA(hd, 0, 1, 0) - shiftA(hd, 0, -1, 0)) / 2;
okG = obs & shiftA(obs, 1, 0, false) & shiftA(obs, -1, 0, false) & ...
      shiftA(obs, 0, 1, false) & shiftA(obs, 0, -1, false);
gn = sqrt(gx .^ 2 + gy .^ 2);
okG = okG & gn > S.riser_min / 2 & gn < S.riser_max & (gx * u(1) + gy * u(2)) > cosd(30) * gn;
g = [sum(gx(okG)); sum(gy(okG))];
if norm(g) > 1e-6
    u = g / norm(g);
end
v = [-u(2); u(1)];
sc = cx * u(1) + cy * u(2);                % along u
tc = cx * v(1) + cy * v(2);                % across
sMed = zeros(nL, 1); tLo = zeros(nL, 1); tHi = zeros(nL, 1);
for k = 1:nL
    in = near & abs(hd - lev(k)) <= S.tol;
    if ~any(in(:)), continue, end
    sMed(k) = median(sc(in));
    tq = sort(tc(in));
    c0 = numel(tq);
    tLo(k) = tq(max(1, round(0.02 * c0)));
    tHi(k) = tq(max(1, round(0.98 * c0)));
end

% --- chain of riser-sized steps moving forward, around the level nearest the
% robot. Started from the lowest level, it kept one step far below and dropped
% the three at the robot while the treads in between were hidden (S17 down,
% seeds 5 and 10; seed 10 fell) -------------------------------------------
k0 = 1; dMin = inf;
for k = 1:nL
    in = near & abs(hd - lev(k)) <= S.tol;
    if ~any(in(:)), continue, end
    dk = min(cx(in) .^ 2 + cy(in) .^ 2);
    if dk < dMin
        dMin = dk; k0 = k;
    end
end
link = false(nMax + 1, 1);                  % link(k): level k is one step above k-1
for k = 2:nL
    dz = lev(k) - lev(k - 1);
    link(k) = dz >= S.riser_min && dz <= S.riser_max && sMed(k) > sMed(k - 1);
end
kA = k0; kB = k0;
for k = k0:-1:2
    if kA == k && link(k), kA = k - 1; end
end
for k = k0 + 1:nL
    if kB == k - 1 && link(k), kB = k; end
end
nS = min(kB - kA, nMax);
if nS < 1
    return
end
for k = 1:nS + 1                            % from here on, level 1 = lowest of the chain
    lev(k) = lev(kA + k - 1); sMed(k) = sMed(kA + k - 1);
    tLo(k) = tLo(kA + k - 1); tHi(k) = tHi(kA + k - 1);
end
% lateral extent: overlap of the treads found (the bottom landing is wider)
tA = -inf; tB = inf;
for k = 2:nS + 1
    tA = max(tA, tLo(k)); tB = min(tB, tHi(k));
end
if tB - tA < 2 * res
    return
end
tA = tA - res / 2; tB = tB + res / 2;

% --- riser lines, strip by strip -----------------------------------------
% Cells whose points spread more than S.clean_std in height hold riser points.
% The edge is the centroid along u of the riser points between the last clean
% lower cell and the first clean upper one (weight: count x height variance
% of each cell), or midway between the two if no cell lies in between. Two passes: the first fits the common slope of the riser
% lines across the stair and turns u by it, the second gives the edges.
mu = double(s.sum ./ max(s.cnt, 1));
vr = max(double(s.sum2 ./ max(s.cnt, 1)) - mu .^ 2, 0);
clean = sqrt(vr) <= S.clean_std;
cnt = double(s.cnt);
wr = cnt .* vr;                             % riser point mass of a cell
edge = zeros(nMax, 1); good = 0; tried = 0;
nStrip = max(floor((tB - tA - 2 * S.lat_margin) / res), 0);
for pass = 1:2
    good = 0; tried = 0; nF = nS;
    stt = 0; sts = 0; sss = 0; nP = 0;          % slope fit sums (centred per riser)
    for k = 1:nS
        L0 = lev(k); L1 = lev(k + 1);
        band = obs & clean & sc > sMed(k) - S.span & sc < sMed(k + 1) + S.span;
        isLo = band & abs(hd - L0) <= S.tol & sc < sMed(k + 1);
        isHi = band & abs(hd - L1) <= S.tol & sc > sMed(k);
        es = zeros(max(nStrip, 1), 1); ts = es; ne = 0;
        for q = 1:nStrip
            tq = tA + S.lat_margin + (q - 0.5) * res;
            strip = abs(tc - tq) <= res / 2;
            tried = tried + 1;
            a = isLo & strip; bb = isHi & strip;
            if ~any(a(:)) || ~any(bb(:)), continue, end
            sA = max(sc(a)); sB = min(sc(bb));
            if sB > sA && sB - sA <= S.max_gap + 1.5 * res
                ne = ne + 1;
                mid = strip & obs & ~clean & sc > sA & sc < sB;
                if any(mid(:)) && sum(wr(mid)) > 0
                    es(ne) = sum(wr(mid) .* sc(mid)) / sum(wr(mid));
                elseif sB - sA > 1.5 * res
                    % no riser points and a gap: seen from above, the lower tread
                    % is hidden next to the riser. The edge cell of the upper
                    % tread is only partly on it: its share = its point count
                    % over the next cell's
                    nxt = bb & sc > sB + 0.5 * res & sc < sB + 1.5 * res;
                    c1 = sum(cnt(bb & sc < sB + 0.5 * res)); c2 = max(cnt(nxt));
                    fr = 1;
                    if ~isempty(c2) && c2 > 0, fr = min(c1 / c2, 1); end
                    es(ne) = sB + res / 2 - fr * res;
                else
                    es(ne) = (sA + sB) / 2;
                end
                ts(ne) = tq;
            end
        end
        if ne == 0
            nF = k - 1;
            break
        end
        good = good + ne;
        edge(k) = median(es(1:ne));
        if ne >= 3
            dt = ts(1:ne) - mean(ts(1:ne)); ds = es(1:ne) - mean(es(1:ne));
            stt = stt + sum(dt .^ 2); sts = sts + sum(dt .* ds); nP = nP + ne;
        end
    end
    nS = nF;
    if nS < 1
        return
    end
    if pass == 1 && stt > 0
        a = atan(sts / stt);                   % riser line: s = s0 + tan(a) t
        Rr = [cos(a) sin(a); -sin(a) cos(a)];
        u = Rr * u; v = [-u(2); u(1)];
        sc = cx * u(1) + cy * u(2);
        tc = cx * v(1) + cy * v(2);
    end
end

% --- outputs ------------------------------------------------------------
st.detected = true;
st.n_steps = int32(nS);
st.direction = u;
st.width = tB - tA;
st.landing_z = [lev(1); lev(nS + 1)];
for k = 1:nS
    st.riser_h(k) = lev(k + 1) - lev(k);
    if k < nS
        st.tread_d(k) = edge(k + 1) - edge(k);
    end
    p0 = pB(1:2) + edge(k) * u;
    st.nosing(:, 1, k) = [p0 + tA * v; lev(k + 1)];
    st.nosing(:, 2, k) = [p0 + tB * v; lev(k + 1)];
end
st.confidence = good / max(tried, 1);
end

function B = shiftA(A, dx, dy, fill)
% B(i, j) = A(i + dx, j + dy), fill outside.
B = A;
B(:) = fill;
n = size(A, 1);
xs = max(1, 1 + dx):min(n, n + dx);
ys = max(1, 1 + dy):min(n, n + dy);
B(xs - dx, ys - dy) = A(xs, ys);
end
