function [w, s] = spinFit(s, tc, z, sg, wn, fresh, G, B, K)
%SPINFIT Spin of a flying ball from all its camera points since the launch.
%   [w, s] = spinFit(s, tc, z, sg, wn, fresh, G, B, K): one new point z (measured centre, W)
%   with noise sg, taken at tc. The physics of the flight is fitted to all points so far
%   (ballFit), from the last result on; a fit that does not explain the points
%   (chi-square per value above K.c_bad) starts again from the spins K.w0 (columns), or
%   with K.net from wn (3 x 2, the network's spin, spinNet; zero without it). w: spin (rad/s, W) before and after the bounce on the table (3 x 2); wn until
%   K.n_min points are in and while no fit explains the points. fresh: a new flight.
%   Unlike spinNet it also uses the points older than 0.45 s: the side spin bends the
%   path by a few cm only, which takes the whole flight to see.
%   s: ballEkfInit().fit.
%#codegen
if fresh, s.n = 0; s.ok = false; s.w(:) = 0; end
[Rf, f0] = playFrame(G);
N = size(s.Z, 2);
if s.n < N
    s.n = s.n + 1;
    s.T(s.n) = tc; s.Z(:, s.n) = Rf' * (z(:) - f0); s.sg(s.n) = sg;
    if s.n >= K.n_min && mod(s.n - K.n_min, K.every) == 0
        n = s.n; m = 8;
        d = s.T(m) - s.T(1);
        v0 = (s.Z(:, m) - s.Z(:, 1)) / d + [0; 0; 9.81 / 2 * d];
        w0 = Rf' * wn(:, 1);
        if ~s.ok, s.th = [s.Z(:, 1); v0; w0]; end
        [th, C, x1, w1, c] = ballFit(s.th, s.T, s.Z, s.sg, n, G, B, K);
        if c > K.c_bad * 3 * n
            for j = 1:size(K.w0, 2)
                if K.net, wj = w0; else, wj = K.w0(:, j); end
                [th2, C2, x2, w2, c2] = ballFit([s.Z(:, 1); v0; wj], s.T, s.Z, s.sg, n, G, B, K);
                if c2 < c, th = th2; C = C2; x1 = x2; w1 = w2; c = c2; end
                if K.net || c <= K.c_bad * 3 * n, break, end
            end
        end
        s.ok = c <= K.c_bad * 3 * n;
        s.th = th; s.sd = sqrt(max(diag(C(7:9, 7:9)), 0));
        s.w = Rf * [th(7:9), afterBounce(x1, w1, th(7:9), G, B)];
    end
end
if s.ok, w = s.w; else, w = wn; end
end

function w = afterBounce(x, w, w0, G, B)
% Spin after the bounce: w itself once it has bounced, else from the flight on to the table.
if any(w ~= w0), return, end
p = x(1:3); v = x(4:6);
for k = 1:150
    [p1, v1] = ballFlightSpin(p, v, w, 0.01, B);
    if v1(3) < 0 && p1(3) < G.z + B.r
        [~, w] = ballBounceSpin(v1, w, [0; 0; 1], zeros(3, 1), G.e, G.mu, G.grip, B.r);
        return
    end
    p = p1; v = v1;
end
end
