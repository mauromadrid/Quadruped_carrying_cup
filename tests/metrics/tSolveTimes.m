classdef tSolveTimes < matlab.unittest.TestCase
    % Unit tests for metrics.solveTimes (NFR-04) on hand-made diag logs.

    methods (Static)
        function run = fakeRun(tMpc, tQp, status)
            % 1 s at 500 Hz; MPC solve times held over 5 samples (100 Hz)
            n = 500;
            run.diag.t = (0:n - 1)' * 0.002;
            run.diag.mpc_solve_time = repelem(tMpc(:), 5);
            run.diag.qp_solve_time = tQp(:);
            run.diag.qp_status = int32(status(:));
        end
    end

    methods (Test)
        function fastSolvesPassShould(tc)
            tm = 0.003 + 1e-5 * (1:100)';           % distinct values, 3.0 to 4.0 ms
            run = tc.fakeRun(tm, 0.0005 * ones(500, 1), ones(500, 1));
            r = metrics.solveTimes(run);
            tc.verifyTrue(r.pass.should);
            tc.verifyTrue(r.pass.must);
            tc.verifyEqual(r.qpFailures, 0);
        end

        function p95IsTheMpcLimit(tc)
            % 10 % of the solves at 12 ms: p95 above the Must limit
            tm = 0.002 + 1e-6 * (1:100)';
            tm(1:10:end) = 0.012;
            run = tc.fakeRun(tm, 0.0005 * ones(500, 1), ones(500, 1));
            r = metrics.solveTimes(run);
            tc.verifyGreaterThan(r.mpcP95, 0.010);
            tc.verifyFalse(r.pass.must);
        end

        function eachMpcSolveCountedOnce(tc)
            tm = 0.001 * (1:100)' / 100 + 0.001;
            run = tc.fakeRun(tm, 0.0005 * ones(500, 1), ones(500, 1));
            r = metrics.solveTimes(run, 'Skip', 0);
            tc.verifyEqual(r.mpcMedian, median(tm), 'AbsTol', 1e-12);
        end

        function qpFailuresCounted(tc)
            st = ones(500, 1); st(300:309) = 0;
            run = tc.fakeRun(0.002 + 1e-6 * (1:100)', 0.0005 * ones(500, 1), st);
            r = metrics.solveTimes(run);
            tc.verifyEqual(r.qpFailures, 10);
        end

        function controllerDHasNoMpc(tc)
            % D logs zero solve times: no pass
            run = tc.fakeRun(zeros(100, 1), zeros(500, 1), zeros(500, 1));
            r = metrics.solveTimes(run);
            tc.verifyFalse(r.pass.must);
        end
    end
end
