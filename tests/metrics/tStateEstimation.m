classdef tStateEstimation < matlab.unittest.TestCase
    % Unit tests of metrics.stateError and metrics.nees.

    methods (Test)
        function errorsOfAKnownOffset(tc)
            t = (0:0.01:10)'; N = numel(t);
            gt.t = t;
            gt.p_WB = [0.2 * t, zeros(N, 2)];             % 2 m walked along x
            gt.v_WB = repmat([0.2 0 0], N, 1);
            gt.q_WB = repmat([cos(0.25) 0 0 sin(0.25)], N, 1);   % yaw 0.5 rad
            gt.contact = false(N, 4); gt.contact(t >= 1, 1) = true;
            est = gt;
            est.p_WB(:, 2) = est.p_WB(:, 2) + 0.04;       % 4 cm lateral at the end
            est.v_WB(:, 1) = est.v_WB(:, 1) + 0.03;
            roll = 0.01;                                   % est rolled 0.01 rad in the heading frame
            for k = 1:N
                est.q_WB(k, :) = quatMul(gt.q_WB(k, :), [cos(-roll / 2) sin(-roll / 2) 0 0]);
            end
            est.contact = false(N, 4); est.contact(t >= 1.02, 1) = true;
            r = metrics.stateError(gt, est);
            tc.verifyEqual(r.rmseVel, 0.03, 'AbsTol', 1e-12);
            tc.verifyEqual(r.rmseRollPitch, roll, 'AbsTol', 1e-6);
            tc.verifyEqual(r.yawDrift, 0, 'AbsTol', 1e-6);
            tc.verifyEqual(r.distance, 2, 'AbsTol', 1e-9);
            tc.verifyEqual(r.posDrift, 0.02, 'AbsTol', 1e-9);
            tc.verifyEqual(r.contactDelay, 0.02, 'AbsTol', 1e-9);
        end

        function consistentFilterIsInsideTheBand(tc)
            rng(3);
            N = 200; n = 3; M = 20;
            sig = [0.1 0.2 0.05];
            P = repmat(reshape(sig .^ 2, 1, n), [N 1 M]);
            err = randn(N, n, M) .* reshape(sig, 1, n);
            r = metrics.nees(err, P);
            tc.verifyEqual(r.band, [40.482 83.298] / 20, 'AbsTol', 1e-3);
            tc.verifyEqual(r.avg, n, 'RelTol', 0.05);
            tc.verifyGreaterThan(r.inside, 0.9);
            r2 = metrics.nees(2 * err, P);                 % overconfident by 2x in sigma
            tc.verifyLessThan(r2.inside, 0.05);
            tc.verifyEqual(r2.avg, 4 * n, 'RelTol', 0.05);
        end

        function fullCovarianceMatchesDiagonal(tc)
            rng(4);
            N = 5; n = 2; M = 3;
            err = randn(N, n, M);
            Pd = 0.5 + rand(N, n, M);
            Pf = zeros(N, n, n, M);
            for j = 1:M, for k = 1:N, Pf(k, :, :, j) = diag(Pd(k, :, j)); end, end
            tc.verifyEqual(metrics.nees(err, Pf).eps, metrics.nees(err, Pd).eps, 'AbsTol', 1e-12);
        end
    end
end

function q = quatMul(a, b)
q = [a(1)*b(1) - a(2:4)*b(2:4)', a(1)*b(2:4) + b(1)*a(2:4) + cross(a(2:4), b(2:4))];
end