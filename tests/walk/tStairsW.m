classdef tStairsW < matlab.unittest.TestCase
    % G3 gate runs: controller W crawls up and backward down ENV-S17 (set N) with the
    % perceived stair model (Perception REAL, never ground-truth stairs,
    % SCN-07) and meets the STR-04, 05, 07, 08, 10 Must levels
    % (metrics.stairRun). About 15 min each. runTests('walk').

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus');
        end
    end

    methods (Test)
        function climbsS17(tc)
            [run, r] = walkRun('CRAWL', 3.0, 40, 'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W');
            tc.verifyFalse(r.fall);
            env = envGeometry('S17', 6);
            p = run.gt.state.p_WB(end, :);
            tc.verifyGreaterThan(p(1), env.x0(end));              % on the top landing
            tc.verifyGreaterThan(p(3), env.top(end) + 0.45);
            s = metrics.stairRun(run, env);
            tc.verifyTrue(s.pass.must, 'STR Must levels on the climb');
            tc.verifyTrue(metrics.shinContact(run, env, 'After', 3).pass, 'shins clear of the stairs on the climb');
            tc.verifyLessThanOrEqual(s.timePerRiser, 4.0);
        end

        function descendsS17(tc)
            [run, r] = walkRun('CRAWL', 0.3, 45, 'Env', 'S17', 'Perception', 'REAL', ...
                'Controller', 'W', 'Start', [3.2 0 1.02 0], 'GoalYaw', 0);   % backward: facing down, the shins pass through the steps (G4)
            tc.verifyFalse(r.fall);
            env = envGeometry('S17', 6);
            p = run.gt.state.p_WB(end, :);
            tc.verifyLessThan(p(1), env.x0(2));                   % on the bottom landing
            tc.verifyLessThan(p(3), 0.65);
            s = metrics.stairRun(run, env);
            tc.verifyTrue(s.pass.must, 'STR Must levels on the descent');
            tc.verifyTrue(metrics.shinContact(run, env, 'After', 3).pass, 'shins clear of the stairs on the descent');
            tc.verifyLessThanOrEqual(s.timePerRiser, 4.0);
        end
    end
end
