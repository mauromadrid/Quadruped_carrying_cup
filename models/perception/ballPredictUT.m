function [x, P, hit] = ballPredictUT(x, P, T, t0, pad, Pp)
%BALLPREDICTUT Unscented version of ballPredict (same interface), for the
%   UKF comparison: 2n+1 sigma points (n = 6, alpha 1, beta 2, kappa 0)
%   through the flight and paddle impact; each point also returns its
%   process noise (ballPredict with zero covariance), averaged with the
%   weights. Sigma points on both sides of the blade edge or timing capture
%   the hit's nonlinearity that the EKF linearises away. hit: 1 when the
%   mean point hit.
%#codegen
n = 6;
lam = 0;                         % alpha^2 (n + kappa) - n with alpha 1, kappa 0
S = chol(0.5 * (P + P') + 1e-12 * eye(n), 'lower');
X = [x, x + sqrt(n + lam) * S, x - sqrt(n + lam) * S];
wm = [lam / (n + lam), repmat(1 / (2 * (n + lam)), 1, 2 * n)];
wc = wm; wc(1) = wc(1) + 2;      % beta 2 (with alpha 1: + (1 - alpha^2 + beta))
Y = zeros(n, 2 * n + 1);
Q = zeros(n);
hit = 0;
for i = 1:2 * n + 1
    [Y(:, i), Qi, hi] = ballPredict(X(:, i), zeros(n), T, t0, pad, Pp);
    Q = Q + wm(i) * Qi;
    if i == 1, hit = hi; end
end
x = Y * wm';
P = Q;
for i = 1:2 * n + 1
    e = Y(:, i) - x;
    P = P + wc(i) * (e * e');
end
P = 0.5 * (P + P');
end
