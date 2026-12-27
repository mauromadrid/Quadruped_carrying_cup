classdef tMakeScenario < matlab.unittest.TestCase
    %TMAKESCENARIO Scenario generation (requirements 1.2 and 1.3).
    methods (Test)
        function nominal(tc)
            s = makeScenario(defaultCfg());
            tc.verifyEqual(s.mu, 0.6);
            tc.verifyEqual(s.payload_scale, 1);
            tc.verifyEqual([s.riser_dh(:); s.tread_dd(:); s.start_pose(:)], zeros(24, 1));
            tc.verifyEqual(s.env, int32(1));
        end

        function setRInsideRanges(tc)
            for seed = 1:20
                cfg = defaultCfg(); cfg.env = 'S20'; cfg.seed = seed;
                s = makeScenario(cfg);
                tc.verifyTrue(s.mu >= 0.4 && s.mu <= 0.9);
                tc.verifyLessThanOrEqual(max(abs(s.riser_dh)), 0.01);
                tc.verifyLessThanOrEqual(max(abs(s.tread_dd)), 0.02);
                tc.verifyLessThanOrEqual(abs(s.payload_scale - 1), 0.2);
                tc.verifyLessThanOrEqual(max(abs(s.start_pose(1:2))), 0.05);
                tc.verifyEqual(s.start_pose(3), 0);
                tc.verifyLessThanOrEqual(abs(s.start_pose(4)), deg2rad(5));
            end
        end

        function seedRepeatsAndDiffers(tc)
            a = defaultCfg(); a.seed = 1; b = a; b.seed = 2;
            tc.verifyEqual(makeScenario(a), makeScenario(a));
            tc.verifyNotEqual(makeScenario(a).mu, makeScenario(b).mu);
        end

        function overrideAndUnknownField(tc)
            c = defaultCfg(); c.seed = 4; c.scenario.mu = 0.33;
            tc.verifyEqual(makeScenario(c).mu, 0.33);
            c.scenario = struct('friction', 1);
            tc.verifyError(@() makeScenario(c), ?MException);
        end
    end
end