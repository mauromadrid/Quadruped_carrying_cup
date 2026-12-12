classdef tWalkD < matlab.unittest.TestCase
    % G2 gate runs of baseline controller D on set N (ground truth, flat ground
    % unless noted). Slow: about 40 min in all at RTF 0.015. runTests('walk').

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus');
        end
    end

    methods (Test)
        function trotsTwoMetres(tc)
            [run, r] = walkRun('TROT', 2, 6);
            tc.verifyFalse(r.fall);
            p = run.gt.state.p_WB(end, :);
            tc.verifyGreaterThan(p(1), 1.8);
            tc.verifyLessThan(abs(p(2)), 0.1);
        end

        function crawlsHalfAMetre(tc)
            [run, r] = walkRun('CRAWL', 0.5, 8, 'Rebuild', false);
            tc.verifyFalse(r.fall);
            tc.verifyGreaterThan(run.gt.state.p_WB(end, 1), 0.4);
        end

        function missionStandScanWalk(tc)
            [run, r] = walkRun('TROT', 2, 14, 'Mission', 'REAL', 'Perception', 'REAL');
            tc.verifyFalse(r.fall);
            m = run.mission.mode;
            seq = m([true; diff(double(m)) ~= 0]);
            tc.verifyEqual(seq(1:4)', [MissionMode.STAND MissionMode.SCAN MissionMode.WALK MissionMode.DONE]);
            sc = metrics.scanStill(run);
            tc.verifyTrue(sc.pass.scn03 && sc.pass.scn06);
            mp = run.map;
            k = numel(mp.t);
            map = struct('origin', squeeze(mp.origin(k, :))', 'res', mp.res(k), ...
                'observed', squeeze(mp.observed(k, :, :)), 'height', squeeze(mp.height(k, :, :)));
            i0 = find(run.gt.t >= sc.t0, 1);
            c = metrics.scanCoverage(map, run.gt.state.p_WB(i0, :), envGeometry('FLAT', 6));
            tc.verifyTrue(c.pass.scn02, sprintf('SCN-02 %.1f %%', 100 * c.near));
        end
    end
end