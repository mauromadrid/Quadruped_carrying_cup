function f = tableFit(p, K, G)
%TABLEFIT Where the table is, from lidar points in the believed play frame.
%   f = tableFit(p, K, G): p (nx3) points moved with the estimated robot pose into the
%   play frame, G params.table. The points on the table (its underside and rim, the lidars
%   are lower) end at its near edge and at both sides; their outline is compared with the
%   known one. f.d [x y yaw] is how the table appears moved and turned (about the middle of
%   its near edge), f.z its height error, f.ok whether enough of the outline was seen.
%#codegen
f = struct('d', zeros(3, 1), 'z', 0, 'ok', false, 'n', 0);
d = zeros(3, 1);
zl = G.h - K.thick;
nb = K.nb;
for it = 1:K.iter
    c = cos(d(3)); s = sin(d(3)); wide = double(it <= 2);        % looser at first, the start can be 10 cm off
    x = c * (p(:, 1) - G.x0 - d(1)) + s * (p(:, 2) - G.y0 - d(2));        % table frame: along, from the near edge
    y = -s * (p(:, 1) - G.x0 - d(1)) + c * (p(:, 2) - G.y0 - d(2));       % across, from the centre line
    in = abs(p(:, 3) - (zl + G.h) / 2) < K.band & x > -K.m(1 + wide) & x < K.len & abs(y) < G.width / 2 + K.m(1 + wide);
    if nnz(in) < K.n_min, return, end
    f.n = nnz(in);
    A = zeros(3 * nb, 3); b = zeros(3 * nb, 1); n = 0;
    for k = 1:nb
        yk = -G.width / 2 + 0.05 + (k - 1) * (G.width - 0.1) / nb;        % near edge
        q = x(in & y > yk & y <= yk + (G.width - 0.1) / nb);
        if numel(q) >= K.n_bin, n = n + 1; b(n) = low(q, K.q) + K.rim; A(n, :) = [1, 0, -(yk + 0.5 * (G.width - 0.1) / nb)]; end
        xk = 0.05 + (k - 1) * (K.len - 0.05) / nb; xm = xk + 0.5 * (K.len - 0.05) / nb;   % both sides at the same place, so that what is missing at the rim cancels
        w = in & x > xk & x <= xk + (K.len - 0.05) / nb;
        if nnz(w) >= 2 * K.n_bin
            e = 0.5 * (low(y(w), 2 / nnz(w)) - low(-y(w), 2 / nnz(w))); wd = -low(-y(w), 2 / nnz(w)) - low(y(w), 2 / nnz(w));
            if abs(wd - G.width) < K.w_tol(1 + wide), n = n + 1; b(n) = e; A(n, :) = [0, 1, xm]; end
        end
    end
    if n < K.n_line || nnz(A(1:n, 2)) < 3 || nnz(A(1:n, 1)) < 3, return, end
    w = ones(n, 1); u = zeros(3, 1);
    for r = 1:4
        u = (A(1:n, :)' * (w .* A(1:n, :)) + 1e-9 * eye(3)) \ (A(1:n, :)' * (w .* b(1:n)));
        w = 1 ./ max(abs(b(1:n) - A(1:n, :) * u), 0.004);
    end
    d = d + [c -s 0; s c 0; 0 0 1] * u;
end
q = sort(p(in & x > 0.1 & abs(y) < G.width / 2 - 0.1, 3));
if numel(q) < 20, return, end
f.z = q(ceil(numel(q) / 2)) - zl;
f.d = d; f.ok = true;
end

function v = low(q, a)
% The value below which the share a of q lies.
s = sort(q); v = s(max(ceil(a * numel(s)), 1));
end
