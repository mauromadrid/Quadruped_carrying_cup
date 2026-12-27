classdef tCupTracking < matlab.unittest.TestCase
    % Unit tests of metrics.cupTracking on made-up logs.
    methods (Test)
        function knownOffset(tc)
            run = logs(0.03);
            r = metrics.cupTracking(run);
            tc.verifyEqual([r.rms r.max], [0.03 0.03], 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.must);
            tc.verifyFalse(r.pass.should);
        end
        function nanWithoutCarryTask(tc)
            run = logs(0);
            run.ee_ref.task(:) = EeTask.POSTURE;
            r = metrics.cupTracking(run);
            tc.verifyTrue(isnan(r.rms));
        end
    end
end

function run = logs(dy)
stubData('EeRefBus');                % loads the dictionary enums
t = (0:0.002:1)'; te = (0:0.02:1)';
run.gt.t = t;
run.gt.cup = struct('active', true(size(t)), 'p_cup', [0.5 * t, 0 * t + dy, 0 * t + 1]);
run.ee_ref = struct('t', te, 'p', [0.5 * te, 0 * te, 0 * te + 1], 'task', repmat(EeTask.CARRY_CUP, numel(te), 1));
end