function r = nees(err, P, opts)
%NEES Normalised estimation error squared over Monte Carlo runs (EST-05).
%   r = metrics.nees(err, P): err N x n x M errors (time, state, run), P the
%   matching covariances, N x n x n x M, or N x n x M for diagonals only.
%   eps(k, j) = err' P^-1 err; r.mean = mean over runs (N x 1); r.band =
%   two-sided chi2 band of the mean, chi2_{nM}(a/2, 1-a/2) / M (a = 0.05);
%   r.inside = share of times with r.mean inside the band; r.avg = time
%   average of r.mean (should be close to n for a consistent filter).
%   The same function gives NIS when err is an innovation and P its S.
arguments
    err double
    P double
    opts.alpha (1,1) double = 0.05
end
[N, n, M] = size(err);
e = zeros(N, M);
diagOnly = ~(ndims(P) == 4 || (M == 1 && ndims(P) == 3));   % full: N x n x n (x M)
for j = 1:M
    for k = 1:N
        x = reshape(err(k, :, j), n, 1);
        if diagOnly
            e(k, j) = sum(x .^ 2 ./ reshape(P(k, :, j), n, 1));
        else
            e(k, j) = x' * (reshape(P(k, :, :, j), n, n) \ x);
        end
    end
end
r.eps = e;
r.mean = mean(e, 2);
r.band = [chi2q(opts.alpha / 2, n * M), chi2q(1 - opts.alpha / 2, n * M)] / M;
r.inside = mean(r.mean >= r.band(1) & r.mean <= r.band(2));
r.avg = mean(r.mean);
r.n = n;
r.M = M;
end

function x = chi2q(p, k)
x = 2 * gammaincinv(p, k / 2);
end