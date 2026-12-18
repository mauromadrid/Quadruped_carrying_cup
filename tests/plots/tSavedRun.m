classdef tSavedRun < matlab.unittest.TestCase
    % saveRun and openRun: nothing is lost between a simulation and its file.
    properties
        Dir
    end
    methods (TestMethodSetup)
        function folder(tc)
            tc.Dir = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
        end
    end
    methods (Test)
        function roundTripKeepsEverything(tc)
            stubData('MissionCmdBus');                     % loads the dictionary enums
            run = makeTestRun();
            run.mission = struct('t', (0:2)', 'mode', [MissionMode.STAND; MissionMode.WALK; MissionMode.WALK]);
            cfg = defaultCfg(); cfg.env = 'S17';
            f = tc.save_(run, struct('fall', false), cfg, 'a b/c');
            [got, info, r] = openRun(f);
            tc.verifyEqual(got.gt, run.gt);
            tc.verifyClass(got.mission.mode, 'int32');
            tc.verifyTrue(all(got.mission.mode == int32(run.mission.mode)));
            e = info.enums.MissionMode;
            tc.verifyEqual(e.name{e.value == got.mission.mode(2)}, 'WALK');
            tc.verifyEqual(info.cfg, cfg);
            tc.verifyNotEmpty(info.commit);
            tc.verifyFalse(r.fall);
        end
        function twoRunsInOneSecondGetTwoFiles(tc)
            a = tc.save_(makeTestRun(), struct(), struct(), 'x');
            b = tc.save_(makeTestRun(), struct(), struct(), 'x');
            tc.verifyNotEqual(a, b);
            tc.verifyEqual(numel(dir(fullfile(tc.Dir, '*.mat'))), 2);
        end
        function unknownNameIsAnError(tc)
            tc.verifyError(@() openRun('no such run anywhere'), ?MException);
        end
    end
    methods
        function f = save_(tc, varargin)
            [~, f] = evalc('saveRun(varargin{:}, ''Folder'', tc.Dir)');
        end
    end
end
