classdef tKeepUpL1 < matlab.unittest.TestCase
    % Fun task level L1 (FUN-01, FUN-06): the robot stands with the paddle and
    % keeps the ball bouncing, ball estimated from the stereo detections
    % (Perception REAL). 20 s simulated, about 7 min. runTests('walk').

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus');
            stubData('GroundTruthBus');
        end
    end

    methods (Test)
        function keepsTheBallUp(tc)
            [run, r] = keepUpRun(20);
            tc.verifyTrue(r.pass.fun01, sprintf('FUN-01: %d hits, lost at %.2f s', r.hits, r.tLost));
            tc.verifyTrue(r.pass.fun06, sprintf('FUN-06: slip %.1f mm', 1000 * r.slip));
            % FUN-05: ball estimate 100 ms before each hit (planner input)
            b = run.ball; g = run.gt;
            kh = find([false; diff(g.v_ball(:, 3)) > 0.5]);
            err = zeros(numel(kh), 1);
            for i = 1:numel(kh)
                kb = find(b.t >= g.t(kh(i)) - 0.1, 1);
                kg = find(g.t >= b.t(kb), 1);
                err(i) = norm(b.p(kb, :) - g.p_ball(kg, :));
            end
            tc.verifyLessThan(max(err), 0.05);
        end
    end
end
