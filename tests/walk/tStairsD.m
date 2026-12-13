classdef tStairsD < matlab.unittest.TestCase
    % G3 gate run: controller D climbs ENV-S17 (set N) with the perceived
    % stair model (Perception REAL, never ground-truth stairs, SCN-07).
    % About 13 min. runTests('walk').
    % The descent (start [3.2 0 1.02 pi]) is not here yet: D reaches the
    % last step and falls there (docs/gates/G3.md).

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus');
        end
    end

    methods (Test)
        function climbsS17(tc)
            [run, r] = walkRun('CRAWL', 3.0, 40, 'Env', 'S17', 'Perception', 'REAL');
            tc.verifyFalse(r.fall);
            env = envGeometry('S17', 6);
            p = run.gt.state.p_WB(end, :);
            tc.verifyGreaterThan(p(1), env.x0(end));              % on the top landing
            tc.verifyGreaterThan(p(3), env.top(end) + 0.45);
            s = metrics.stairRun(run, env);
            tc.verifyLessThanOrEqual(s.timePerRiser, 4.0);        % STR-05 Must
            tc.verifyLessThanOrEqual(s.maxRoll, deg2rad(10));     % STR-08 roll
            tc.verifyEqual(s.armContact, 0);
        end
    end
end
