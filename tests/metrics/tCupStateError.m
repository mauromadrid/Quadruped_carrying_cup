classdef tCupStateError < matlab.unittest.TestCase
    % Unit tests of metrics.cupStateError on made-up logs.
    methods (Test)
        function perfectEstimateHasNoError(tc)
            [g, e] = logs();
            r = metrics.cupStateError(g, e);
            tc.verifyEqual([r.rmsAng r.rmsRate r.rmsRise r.rmsPos r.rmsWaiter], zeros(1, 5), 'AbsTol', 1e-12);
            tc.verifyEqual(r.marginEst, r.marginTrue, 'AbsTol', 1e-12);
        end
        function knownOffsets(tc)
            [g, e] = logs();
            e.slosh_ang = e.slosh_ang + [0.03 0.04];
            e.wall_rise_est = e.wall_rise_est + 0.002;
            r = metrics.cupStateError(g, e);
            tc.verifyEqual([r.rmsAng r.maxAng], [0.05 0.05], 'AbsTol', 1e-12);
            tc.verifyEqual(r.maxRise, 0.002, 'AbsTol', 1e-12);
        end
        function nanWhenNotHeld(tc)
            [g, e] = logs();
            e.active(:) = false;
            r = metrics.cupStateError(g, e);
            tc.verifyTrue(isnan(r.rmsAng));
        end
    end
end

function [g, e] = logs()
t = (0:0.01:2)'; n = numel(t);
g = struct('t', t, 'active', true(n, 1), 'valid', true(n, 1), 'p_cup', [t 0*t 0*t], ...
    'slosh_ang', 0.01 * [t 2*t], 'slosh_rate', 0.1 * [t t], 'wall_rise_est', 0.001 * t, ...
    'spill_margin_est', 1 - 0.05 * t, 'waiter_err', 0.02 * t);
e = g;
k = 1:2:n;                     % slower log
for f = fieldnames(g)', e.(f{1}) = g.(f{1})(k, :); end
end