classdef tWalkW < matlab.unittest.TestCase
    % G3 gate run of controller W (SRBD MPC + whole-body force QP) on set N:
    % trot on flat ground with the NFR-04 solve times. About 6 min.
    % runTests('walk').

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus');
        end
    end

    methods (Test)
        function trotsWithSolveTimes(tc)
            [run, r] = walkRun('TROT', 2, 4, 'Controller', 'W');
            tc.verifyFalse(r.fall);
            p = run.gt.state.p_WB;
            tc.verifyGreaterThan(p(end, 1), 1.5);
            tc.verifyLessThan(max(abs(p(:, 2))), 0.05);
            k = run.gt.t > 1;
            tc.verifyLessThan(max(abs(p(k, 3) - 0.546)), 0.02);
            s = metrics.solveTimes(run);
            tc.verifyTrue(s.pass.must, sprintf('NFR-04: MPC p95 %.2f ms, QP p95 %.3f ms', 1000 * s.mpcP95, 1000 * s.qpP95));
            tc.verifyEqual(s.qpFailures, 0);
        end
    end
end
