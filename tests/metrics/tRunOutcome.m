classdef tRunOutcome < matlab.unittest.TestCase
    % Unit tests for metrics.runOutcome (NFR-10; STR-01..03, CUP-01..03, MIS-01).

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
        function standingIsSuccess(tc)
            r = metrics.runOutcome(makeTestRun(), tc.P);
            tc.verifyFalse(r.fall);
            tc.verifyFalse(r.spill);
            tc.verifyTrue(r.goalReached);
            tc.verifyTrue(r.success);
        end

        function nonFootContactIsFall(tc)
            run = makeTestRun();
            run.gt.nonfoot_contact(31:end) = true;        % t = 0.30 s
            r = metrics.runOutcome(run, tc.P);
            tc.verifyTrue(r.fall);
            tc.verifyEqual(r.fallTime, 0.30, 'AbsTol', 1e-12);
            tc.verifyEqual(r.fallCause, 'nonfoot_contact');
            tc.verifyFalse(r.success);
        end

        function rollOver30IsFall(tc)
            run = makeTestRun();
            run.gt.state.q_WB(11:end, :) = repmat(tRunOutcome.quatAbout([1 0 0], deg2rad(31)), 91, 1);
            r = metrics.runOutcome(run, tc.P);
            tc.verifyTrue(r.fall);
            tc.verifyEqual(r.fallCause, 'roll');
        end

        function roll29IsNotFall(tc)
            run = makeTestRun();
            run.gt.state.q_WB(:, :) = repmat(tRunOutcome.quatAbout([1 0 0], deg2rad(29)), 101, 1);
            r = metrics.runOutcome(run, tc.P);
            tc.verifyFalse(r.fall);
        end

        function pitchIsMeasuredFromStairSlope(tc)
            % ENV-S17 slope = atan(17/28) = 31.3 deg. Pitch 55 deg is 23.7 deg
            % beyond the slope (no fall); 65 deg is 33.7 deg beyond (fall).
            run = makeTestRun();
            run.scenario.env = int32(2);
            run.gt.state.q_WB(:, :) = repmat(tRunOutcome.quatAbout([0 1 0], deg2rad(-55)), 101, 1);
            tc.verifyFalse(metrics.runOutcome(run, tc.P).fall);
            run.gt.state.q_WB(:, :) = repmat(tRunOutcome.quatAbout([0 1 0], deg2rad(-65)), 101, 1);
            r = metrics.runOutcome(run, tc.P);
            tc.verifyTrue(r.fall);
            tc.verifyEqual(r.fallCause, 'pitch');
        end

        function pitchOnFlatIsFall(tc)
            run = makeTestRun();
            run.gt.state.q_WB(:, :) = repmat(tRunOutcome.quatAbout([0 1 0], deg2rad(35)), 101, 1);
            tc.verifyTrue(metrics.runOutcome(run, tc.P).fall);
        end

        function lowBaseIsFall(tc)
            run = makeTestRun();
            hMin = 0.5 * tc.P.robot.base_height_stand;
            run.gt.state.p_WB(51:end, 3) = hMin - 0.01;
            r = metrics.runOutcome(run, tc.P);
            tc.verifyTrue(r.fall);
            tc.verifyEqual(r.fallCause, 'height');
            tc.verifyEqual(r.fallTime, 0.50, 'AbsTol', 1e-12);
        end

        function heightIsAboveLocalTerrain(tc)
            % Base 0.5 m above a step at 0.34 m is only 0.16 m above the terrain.
            run = makeTestRun();
            run.gt.state.p_WB(:, 3) = 0.5;
            run.gt.terrain_h_feet(:, :) = 0.34;
            tc.verifyTrue(metrics.runOutcome(run, tc.P).fall);
        end

        function spillOnlyWhenHeld(tc)
            run = makeTestRun();
            run.gt.cup.wall_rise_est(20) = 0.02;
            run.gt.cup.active(20) = false;
            tc.verifyFalse(metrics.runOutcome(run, tc.P).spill);
            run.gt.cup.active(20) = true;
            r = metrics.runOutcome(run, tc.P);
            tc.verifyTrue(r.spill);
            tc.verifyEqual(r.spillTime, 0.19, 'AbsTol', 1e-12);
            tc.verifyFalse(r.success);
        end

        function goalBoxAndTimeLimit(tc)
            % Feet move 2 m forward at t = 0.60 s.
            run = makeTestRun();
            run.gt.state.p_feet(61:end, 1, :) = run.gt.state.p_feet(61:end, 1, :) + 2;
            box = [1.5 3 -1 1 -0.1 0.2];
            r = metrics.runOutcome(run, tc.P, GoalBox=box);
            tc.verifyTrue(r.goalReached);
            tc.verifyEqual(r.goalTime, 0.60, 'AbsTol', 1e-12);
            tc.verifyTrue(r.success);
            r = metrics.runOutcome(run, tc.P, GoalBox=box, TimeLimit=0.5);
            tc.verifyFalse(r.goalReached);
            tc.verifyFalse(r.success);
        end

        function threeFeetInBoxIsNotGoal(tc)
            run = makeTestRun();
            run.gt.state.p_feet(:, 1, 1:3) = run.gt.state.p_feet(:, 1, 1:3) + 2;
            r = metrics.runOutcome(run, tc.P, GoalBox=[1.5 3 -1 1 -0.1 0.2]);
            tc.verifyFalse(r.goalReached);
        end
    end
end
