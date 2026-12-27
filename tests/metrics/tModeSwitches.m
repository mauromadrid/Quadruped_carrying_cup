classdef tModeSwitches < matlab.unittest.TestCase
    % Unit tests for metrics.modeSwitches (MIS-02, MIS-03) and metrics.sliceRun.

    methods (TestClassSetup)
        function loadEnums(~)
            stubData('MissionCmdBus');                  % defines MissionMode from the dictionary
        end
    end

    methods
        function run = missionLike(~)
            run = makeTestRun(3001, 0.001);             % 3 s standing
            t = run.gt.t;
            run.gt.tau_applied = zeros(numel(t), 18);
            run.gt.state.v_WB = zeros(numel(t), 3);
            tm = (0:0.02:3)';
            mode = repmat(MissionMode.STAND, numel(tm), 1);
            mode(tm >= 1 - 1e-9) = MissionMode.SCAN;
            mode(tm >= 2 - 1e-9) = MissionMode.DONE;
            run.mission = struct('t', tm, 'mode', mode);
        end
    end

    methods (Test)
        function calmSwitchesPass(tc)
            r = metrics.modeSwitches(tc.missionLike());
            tc.verifyEqual(r.t, [1; 2], 'AbsTol', 1e-9);
            tc.verifyEqual(r.to, int32([MissionMode.SCAN; MissionMode.DONE]));
            tc.verifyEqual(r.tDone, 2, 'AbsTol', 1e-9);
            tc.verifyEqual([r.jump r.dv], zeros(2));
            tc.verifyTrue(r.pass.mis02 && r.pass.mis03 && r.should.mis03);
        end

        function torqueStepAtTheSwitchIsFound(tc)
            run = tc.missionLike();
            P = plantParams();
            run.gt.tau_applied(run.gt.t >= 1.0005, 3) = 0.25 * P.motor.tau_max(3);
            r = metrics.modeSwitches(run);
            tc.verifyEqual(r.jump, [0.25; 0], 'AbsTol', 1e-9);
            tc.verifyFalse(r.pass.mis03);
        end

        function torqueStepElsewhereIsIgnored(tc)
            run = tc.missionLike();
            run.gt.tau_applied(run.gt.t >= 1.5, 3) = 50;
            r = metrics.modeSwitches(run);
            tc.verifyEqual(r.jump, [0; 0]);
        end

        function neverDoneFailsMis02(tc)
            run = tc.missionLike();
            run.mission.mode(run.mission.mode == MissionMode.DONE) = MissionMode.CLIMB;
            r = metrics.modeSwitches(run);
            tc.verifyTrue(isnan(r.tDone));
            tc.verifyFalse(r.pass.mis02);
        end

        function sliceKeepsShapesAndTimes(tc)
            run = tc.missionLike();
            s = metrics.sliceRun(run, 1, 2);
            tc.verifyEqual(s.gt.t([1 end]), [1; 2], 'AbsTol', 1e-9);
            tc.verifySize(s.gt.state.p_feet, [1001 3 4]);
            tc.verifySize(s.gt.tau_applied, [1001 18]);
            tc.verifyEqual(squeeze(s.gt.state.p_feet(1, :, :)), squeeze(run.gt.state.p_feet(1001, :, :)));
        end
    end
end
