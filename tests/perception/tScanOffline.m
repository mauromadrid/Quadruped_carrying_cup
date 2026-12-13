classdef tScanOffline < matlab.unittest.TestCase
    % Lidars + elevation map without the dynamics (tools/perception/scanOffline):
    % the robot stands and sweeps its body yaw for 8 s, as in the SCAN mode.
    % Checks the perception chain against SCN-02, SCN-04 and SCN-05 (~2 min).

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

        function stairModelFromScan(tc)
            % SCN-05 Should on the nominal stairs and on a perturbed set R case
            for seed = [0 3]
                o = scanOffline('S17', 'Seconds', 8, 'Seed', seed);
                r = o.stair;
                tc.verifyGreaterThanOrEqual(r.n, 3, sprintf('seed %d: risers found', seed));
                tc.verifyTrue(r.pass.should, sprintf('seed %d: SCN-05 riser %.1f tread %.1f nosing %.1f mm', ...
                    seed, 1000 * r.maxRiser, 1000 * r.maxTread, 1000 * r.maxNosing));
                tc.verifyEqual(o.stairs.direction(:)', [1 0], 'AbsTol', 0.01);
            end
        end

        function flatHasNoStairs(tc)
            o = scanOffline('FLAT', 'Seconds', 4);
            tc.verifyFalse(o.stairs.detected);
        end

        function flatScanReachesConfidence(tc)
            o = scanOffline('FLAT', 'Seconds', 8);
            tc.verifyGreaterThanOrEqual(o.map.confidence, missionParams().map_conf_ok);
            tc.verifyTrue(o.cov.should.scn02);
        end
    end
end