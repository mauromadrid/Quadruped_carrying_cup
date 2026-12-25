function [u, ok, iter, W] = footForceQp(H, g, cap, mt, mu, W, maxIter)
%FOOTFORCEQP Strictly convex QP over foot forces with a friction pyramid and a cap per foot.
%   min 1/2 u'Hu + g'u, u = [fx fy fz] of each foot and time block, with
%   |fx|, |fy| <= mu fz - mt and fz <= cap. All limits are local to one foot,
%   so an active set is eliminated foot by foot and the whole set is updated at
%   once from the signs of the slacks and multipliers (primal-dual active set).
%   W [5 x nf]: active limits [cap +x -x +y -y]; +x and -x together: the foot
%   is at the tip of its pyramid. ok = false when the set did not settle.
%#codegen
nf = numel(cap); nv = 3 * nf; assert(nv <= 72);
tol = 1e-6; u = zeros(nv, 1); ok = false; iter = 0; best = nf + 1; left = 3;
for it = 1:maxIter
    iter = it;
    % --- free directions: column j of T has up to three entries in one foot
    foot = zeros(nv, 1); T = zeros(3, nv); m = 0; t = zeros(nv, 1);
    for f = 1:nf
        b = 3 * (f - 1); sx = double(W(2, f)) - double(W(3, f)); sy = double(W(4, f)) - double(W(5, f));
        if W(2, f) && W(3, f)
            t(b + 3) = mt(f) / mu;
        else
            if ~(W(2, f) || W(3, f)), m = m + 1; foot(m) = f; T(1, m) = 1; end
            if ~(W(4, f) || W(5, f)), m = m + 1; foot(m) = f; T(2, m) = 1; end
            if W(1, f)
                t(b + 1) = sx * (mu * cap(f) - mt(f)); t(b + 2) = sy * (mu * cap(f) - mt(f)); t(b + 3) = cap(f);
            else
                m = m + 1; foot(m) = f; T(1, m) = sx * mu; T(2, m) = sy * mu; T(3, m) = 1;
                t(b + 1) = -sx * mt(f); t(b + 2) = -sy * mt(f);
            end
        end
    end
    r = g;
    for c = 1:nv, if t(c) ~= 0, for k = 1:nv, r(k) = r(k) + H(k, c) * t(c); end, end, end
    % --- reduced system, Cholesky (upper) and solve
    L = zeros(nv, nv); z = zeros(nv, 1); hc = zeros(nv, 1);
    for j = 1:m
        b = 3 * (foot(j) - 1);
        for k = 1:nv, hc(k) = H(k, b + 1) * T(1, j) + H(k, b + 2) * T(2, j) + H(k, b + 3) * T(3, j); end
        for i = 1:j, a = 3 * (foot(i) - 1); L(i, j) = T(1, i) * hc(a + 1) + T(2, i) * hc(a + 2) + T(3, i) * hc(a + 3); end
        z(j) = -(T(1, j) * r(b + 1) + T(2, j) * r(b + 2) + T(3, j) * r(b + 3));
    end
    for j = 1:m
        for i = 1:j - 1
            s = L(i, j); for k = 1:i - 1, s = s - L(k, i) * L(k, j); end
            L(i, j) = s / L(i, i);
        end
        s = L(j, j); for k = 1:j - 1, s = s - L(k, j) * L(k, j); end
        if s <= 0, return, end
        L(j, j) = sqrt(s);
        s = z(j); for k = 1:j - 1, s = s - L(k, j) * z(k); end
        z(j) = s / L(j, j);
    end
    for j = m:-1:1
        s = z(j); for k = j + 1:m, s = s - L(j, k) * z(k); end
        z(j) = s / L(j, j);
    end
    u = t;
    for j = 1:m, b = 3 * (foot(j) - 1); for a = 1:3, u(b + a) = u(b + a) + T(a, j) * z(j); end, end
    r = g;
    for c = 1:nv, for k = 1:nv, r(k) = r(k) + H(k, c) * u(c); end, end
    % --- new active set
    nw = 0; last = 0; Wn = W;
    for f = 1:nf
        b = 3 * (f - 1); w = false(5, 1); rx = r(b + 1); ry = r(b + 2); rz = r(b + 3);
        if W(2, f) && W(3, f)
            if rz - mu * (abs(rx) + abs(ry)) >= -tol
                w = W(:, f);
            else
                w(2) = rx < 0; w(3) = rx > 0; w(4) = ry < 0; w(5) = ry > 0;
            end
        else
            lim = mu * u(b + 3) - mt(f); lx = 0; ly = 0;
            if W(2, f), lx = -rx; w(2) = lx > -tol; elseif W(3, f), lx = rx; w(3) = lx > -tol; else, w(2) = u(b + 1) > lim + tol; w(3) = u(b + 1) < -lim - tol; end
            if W(4, f), ly = -ry; w(4) = ly > -tol; elseif W(5, f), ly = ry; w(5) = ly > -tol; else, w(4) = u(b + 2) > lim + tol; w(5) = u(b + 2) < -lim - tol; end
            if W(1, f), w(1) = mu * (lx + ly) - rz > -tol; else, w(1) = u(b + 3) > cap(f) + tol; end
            if lim < -tol, w = [false; true; true; true; true]; end
        end
        if any(w ~= W(:, f)), nw = nw + 1; last = f; end
        Wn(:, f) = w;
    end
    if nw == 0, ok = true; return, end
    % the whole set at once while that reduces the number of wrong feet, else one foot at a
    % time (block pivoting; Judice and Pires 1994), which stops the set from cycling
    if nw < best, best = nw; left = 3; else, left = left - 1; end
    if left >= 0, W = Wn; else, W(:, last) = Wn(:, last); end
end
end
