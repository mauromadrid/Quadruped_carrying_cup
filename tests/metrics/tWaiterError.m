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

        function noCupGivesNaN(tc)
            run = makeTestRun();
            run.gt.cup.active(:) = false;
            r = metrics.waiterError(run, tc.P);
            tc.verifyTrue(isnan(r.rms));
        end
    end
end
