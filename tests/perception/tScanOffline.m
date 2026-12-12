classdef tScanOffline < matlab.unittest.TestCase
    % Lidars + elevation map without the dynamics (tools/perception/scanOffline):
    % the robot stands and sweeps its body yaw for 8 s, as in the SCAN mode.
    % Checks the perception chain against SCN-02 and SCN-04 (~1 min).

    methods (TestClassSetup)
        function seed(~)
            rng(0);                                     % lidar range noise
        end
    end

    methods (Test)
        function stairsMapIsAccurate(tc)
            o = scanOffline('S17', 'Seconds', 8);
            tc.verifyTrue(o.acc.should, sprintf('SCN-04 RMSE %.1f mm', 1000 * o.acc.rmse));
            tc.verifyGreaterThan(o.acc.n, 100);
            tc.verifyTrue(o.cov.should.scn02, sprintf('SCN-02 %.1f %%', 100 * o.cov.near));
        end

        function flatScanReachesConfidence(tc)
            o = scanOffline('FLAT', 'Seconds', 8);
            tc.verifyGreaterThanOrEqual(o.map.confidence, missionParams().map_conf_ok);
            tc.verifyTrue(o.cov.should.scn02);
        end
    end
end