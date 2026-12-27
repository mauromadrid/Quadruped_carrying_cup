classdef tScanStill < matlab.unittest.TestCase
    % Unit tests for metrics.scanStill (SCN-03 scan time, SCN-06 slip and drift).

    methods (TestClassSetup)
        function loadEnums(~)
            stubData('MissionCmdBus');                  % defines MissionMode from the dictionary
        end
    end

    methods
        function run = scanRun(~, tStart, tEnd)
            run = makeTestRun(1001, 0.01);              % 10 s standing
            t = run.gt.t;
            mode = repmat(MissionMode.STAND, numel(t), 1);
            mode(t >= tStart) = MissionMode.SCAN;
            mode(t >= tEnd) = MissionMode.WALK;
            run.mission = struct('t', t, 'mode', mode);
        end
    end

    methods (Test)
        function stillScanPasses(tc)
            r = metrics.scanStill(tc.scanRun(1, 6));
            tc.verifyEqual(r.tScan, 5, 'AbsTol', 1e-9);
            tc.verifyEqual([r.slip r.drift], [0 0]);
            tc.verifyTrue(r.pass.scn03 && r.pass.scn06 && r.should.scn03 && r.should.scn06);
        end

        function scanThatNeverEndsFailsScn03(tc)
            r = metrics.scanStill(tc.scanRun(1, 99));
            tc.verifyTrue(isnan(r.tScan));
            tc.verifyFalse(r.pass.scn03);
        end

        function noScanFailsBoth(tc)
            r = metrics.scanStill(tc.scanRun(99, 99));
            tc.verifyFalse(r.pass.scn03 || r.pass.scn06);
        end

        function footSlipIsMeasuredFromScanStart(tc)
            run = tc.scanRun(1, 6);
            t = run.gt.t;
            k = t >= 3;
            run.gt.state.p_feet(k, 1, 2) = run.gt.state.p_feet(k, 1, 2) + 0.015;   % FL slides 1.5 cm
            run.gt.state.p_feet(t < 1, 2, 3) = 0.5;                               % before the scan: ignored
            r = metrics.scanStill(run);
            tc.verifyEqual(r.slip, 0.015, 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.scn06);
            tc.verifyFalse(r.should.scn06);
        end

        function baseDriftAfterTheScanIsIgnored(tc)
            run = tc.scanRun(1, 6);
            t = run.gt.t;
            run.gt.state.p_WB(t > 2 & t < 6, 2) = 0.025;
            run.gt.state.p_WB(t > 6.5, 1) = 1;            % walking afterwards
            r = metrics.scanStill(run);
            tc.verifyEqual(r.drift, 0.025, 'AbsTol', 1e-12);
            tc.verifyFalse(r.pass.scn06);
        end
    end
end