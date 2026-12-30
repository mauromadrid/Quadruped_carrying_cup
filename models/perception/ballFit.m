function [th, C, x1, w1, c] = ballFit(th, T, Z, sg, n, G, B, K)
%BALLFIT Ball state and spin that explain all camera points of a flight.
%   [th, C, x1, w1, c] = ballFit(th, T, Z, sg, n, G, B, K): th = [p; v; w] (9x1, play frame of the
%   table, W's height) at time T(1), start guess in, estimate out. T, Z, sg: capture
%   times, measured centres (3 x N) and noise of the n points so far. The physics
%   (ballFlightSpin, one bounce on the table with ballBounceSpin) is fitted by K.iter
%   damped Gauss-Newton steps with the prior K.w_sd on the spin. C: covariance, x1 and
%   w1: ball [p; v] and spin at the last point. c: cost (chi-square).
%#codegen
r = zeros(3 * size(Z, 2), 1); J = zeros(3 * size(Z, 2), 9);
Wp = [1e-4 * ones(6, 1); 1 ./ K.w_sd(:).^2];
st = [1e-3 * ones(3, 1); 1e-2 * ones(3, 1); 2 * ones(3, 1)];
[r, x1, w1] = res(r, th, T, Z, sg, n, G, B);
c = r' * r + sum(Wp(7:9) .* (th(7:9)).^2);
lam = 1e-3; H = eye(9);
for k = 1:K.iter
    for j = 1:9
        t2 = th; t2(j) = t2(j) + st(j);
        J(:, j) = (res(r, t2, T, Z, sg, n, G, B) - r) / st(j);
    end
    H = J' * J + diag(Wp);
    g = J' * r + [zeros(6, 1); Wp(7:9) .* (th(7:9))];
    for q = 1:4
        t2 = th - (H + lam * diag(diag(H))) \ g;
        t2(7:9) = min(max(t2(7:9), -K.w_max), K.w_max);
        [r2, x2, w2] = res(r, t2, T, Z, sg, n, G, B);
        c2 = r2' * r2 + sum(Wp(7:9) .* (t2(7:9)).^2);
        if c2 < c
            th = t2; r = r2; x1 = x2; w1 = w2; c = c2; lam = lam * 0.2; break
        end
        lam = lam * 10;
    end
end
C = inv(H);
end

function [r, x1, w] = res(r, th, T, Z, sg, n, G, B)
r(:) = 0;
p = th(1:3); v = th(4:6); w = th(7:9); zt = G.z + B.r;
for i = 1:n
    if i > 1
        h = T(i) - T(i - 1); m = max(1, ceil(h / 0.0101)); h = h / m;
        for j = 1:m
            [p1, v1] = ballFlightSpin(p, v, w, h, B);
            if v1(3) < 0 && p1(3) < zt && p(3) > zt - 0.05 && p1(1) > G.x0 && p1(1) < G.x0 + G.len && abs(p1(2) - G.y0) < G.width / 2
                f = min(max((p(3) - zt) / (p(3) - p1(3)), 0), 1);
                [pb, vb] = ballFlightSpin(p, v, w, f * h, B);
                [vb, w] = ballBounceSpin(vb, w, [0; 0; 1], zeros(3, 1), G.e, G.mu, G.grip, B.r);
                [p1, v1] = ballFlightSpin(pb, vb, w, (1 - f) * h, B);
            end
            p = p1; v = v1;
        end
    end
    r(3 * i - 2:3 * i) = (p - Z(:, i)) / sg(i);
end
x1 = [p; v];
end
