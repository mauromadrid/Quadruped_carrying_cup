classdef tWaiterError < matlab.unittest.TestCase
    % Unit tests for metrics.waiterError against hand-computed cases (NFR-10, CUP-05).

    properties
        P
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = defaultParams();
        end
    end

    methods (Static)
        function q = quatAbout(axis, ang)
            axis = axis / norm(axis);
            q = [cos(ang/2), sin(ang/2) * axis];
        end
    end

    methods (Test)
        function uprightAtRestIsZero(tc)
            r = metrics.waiterError(makeTestRun(), tc.P);
            tc.verifyEqual(r.rms, 0, 'AbsTol', 1e-12);
            tc.verifyEqual(r.max, 0, 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.should);
        end

        function staticTiltGivesTiltAngle(tc)
            run = makeTestRun();
            run.gt.cup.q_cup = repmat(tWaiterError.quatAbout([1 0 0], deg2rad(10)), 101, 1);
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.rms, deg2rad(10), 'AbsTol', 1e-9);
            tc.verifyEqual(r.max, deg2rad(10), 'AbsTol', 1e-9);
            tc.verifyFalse(r.pass.must);                  % RMS 10 deg > 5 deg
        end

        function waiterTiltUnderAccelerationIsZero(tc)
            % Accelerating at a = 3 m/s^2 along +x: f = a - g_vec = [3 0 9.81].
            % A perfect waiter tilts the cup about +y by atan(3/9.81).
            run = makeTestRun();
            run.gt.cup.f_spec_cup = repmat([3 0 tc.P.g], 101, 1);
            run.gt.cup.q_cup = repmat(tWaiterError.quatAbout([0 1 0], atan(3 / tc.P.g)), 101, 1);
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.max, 0, 'AbsTol', 1e-9);
        end

        function uprightUnderAccelerationIsLeanAngle(tc)
            run = makeTestRun();
            run.gt.cup.f_spec_cup = repmat([3 0 tc.P.g], 101, 1);
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.max, atan(3 / tc.P.g), 'AbsTol', 1e-9);
        end

        function rmsOfMixedSamples(tc)
            % Half the samples at 0 deg, half at 4 deg: RMS = 4/sqrt(2) deg.
            run = makeTestRun(100);
            run.gt.cup.q_cup(51:100, :) = repmat(tWaiterError.quatAbout([0 1 0], deg2rad(4)), 50, 1);
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.rms, deg2rad(4) / sqrt(2), 'AbsTol', 1e-9);
            tc.verifyEqual(r.max, deg2rad(4), 'AbsTol', 1e-9);
            tc.verifyTrue(r.pass.must);                   % 2.83 <= 5 and 4 <= 15
            tc.verifyFalse(r.pass.should);                % 2.83 > 2
        end

        function onlyHeldSamplesCount(tc)
            run = makeTestRun();
            run.gt.cup.q_cup(1:50, :) = repmat(tWaiterError.quatAbout([1 0 0], deg2rad(40)), 50, 1);
            run.gt.cup.active(1:50) = false;
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.max, 0, 'AbsTol', 1e-12);
            tc.verifyNumElements(r.err, 51);
        end

        function impactSpikeIsFilteredOut(tc)
            % One 2 ms sample of 20 m/s^2 sideways: 64 deg raw. Filtered peak by
            % hand: impulse response peak w*exp(-pi/4) times 20 m/s^2 * 2 ms = 1.7 m/s^2.
            run = makeTestRun(1001, 0.002);
            run.gt.cup.f_spec_cup(500, 1) = 20;
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.raw_max, atan(20 / tc.P.g), 'AbsTol', 1e-9);
            peak = 2 * pi * 15 * exp(-pi / 4) * 20 * 0.002;
            tc.verifyEqual(r.max, atan(peak / tc.P.g), 'RelTol', 0.03);
            tc.verifyTrue(r.pass.must);
        end

        function cutoffIsAt15Hz(tc)
            % Sideways sine of 1 m/s^2: kept at 1 Hz, down to 1/sqrt(2) at 15 Hz.
            n = 2001; t = (0:n-1)' * 0.002;
            for c = [1 15; 1 1/sqrt(2)]
                run = makeTestRun(n, 0.002);
                run.gt.cup.f_spec_cup(:, 1) = sin(2 * pi * c(1) * t);
                r = metrics.waiterError(run, tc.P);
                tc.verifyEqual(max(r.err(r.t > 1)), atan(c(2) / tc.P.g), 'RelTol', 0.01);
            end
        end

        function zeroForceAtTheStartIsIgnored(tc)
            run = makeTestRun(501, 0.002);
            run.gt.cup.f_spec_cup(1, :) = 0;
            r = metrics.waiterError(run, tc.P);
            tc.verifyEqual(r.max, 0, 'AbsTol', 1e-12);
            tc.verifyEqual(r.raw_max, 0, 'AbsTol', 1e-12);
        end

        function noCupGivesNaN(tc)
            run = makeTestRun();
            run.gt.cup.active(:) = false;
            r = metrics.waiterError(run, tc.P);
            tc.verifyTrue(isnan(r.rms));
        end
    end
end
