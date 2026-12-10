classdef tSpillMargin < matlab.unittest.TestCase
    % Unit tests for metrics.spillMargin against hand-computed cases (NFR-10, CUP-04).

    properties
        P
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = defaultParams();   % freeboard 0.02 m
        end
    end

    methods (Test)
        function calmWaterGivesOne(tc)
            r = metrics.spillMargin(makeTestRun(), tc.P);
            tc.verifyEqual(r.value, 1, 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.must);
            tc.verifyTrue(r.pass.should);
        end

        function halfFreeboardGivesHalf(tc)
            run = makeTestRun(11);
            run.gt.cup.wall_rise_est(7) = 0.01;           % peak at t = 0.06 s
            r = metrics.spillMargin(run, tc.P);
            tc.verifyEqual(r.value, 0.5, 'AbsTol', 1e-12);
            tc.verifyEqual(r.tMaxRise, 0.06, 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.must);
            tc.verifyTrue(r.pass.should);                 % >= 0.5 passes Should
        end

        function riseAtFreeboardFailsMust(tc)
            run = makeTestRun();
            run.gt.cup.wall_rise_est(50) = 0.02;
            r = metrics.spillMargin(run, tc.P);
            tc.verifyEqual(r.value, 0, 'AbsTol', 1e-12);
            tc.verifyFalse(r.pass.must);                  % Must is strictly > 0
        end

        function spilledIsNegative(tc)
            run = makeTestRun();
            run.gt.cup.wall_rise_est(10) = 0.03;
            r = metrics.spillMargin(run, tc.P);
            tc.verifyEqual(r.value, -0.5, 'AbsTol', 1e-12);
        end

        function ignoresSamplesWithoutCup(tc)
            run = makeTestRun();
            run.gt.cup.active(1:10) = false;
            run.gt.cup.wall_rise_est(5) = 0.05;           % not held: ignored
            run.gt.cup.wall_rise_est(20) = 0.005;
            r = metrics.spillMargin(run, tc.P);
            tc.verifyEqual(r.value, 0.75, 'AbsTol', 1e-12);
        end

        function noCupGivesNaN(tc)
            run = makeTestRun();
            run.gt.cup.active(:) = false;
            r = metrics.spillMargin(run, tc.P);
            tc.verifyTrue(isnan(r.value));
            tc.verifyFalse(r.pass.must);
        end
    end
end
