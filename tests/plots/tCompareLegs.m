classdef tCompareLegs < matlab.unittest.TestCase
    % compareLegs: figures and table of one saved climb with controller W and one with the learned legs.
    methods (Test)
        function comparesTwoSavedClimbs(tc)
            runs = fullfile(projectRoot(), 'results', 'runs');
            w = dir(fullfile(runs, '20261230_222951_S17_up_W*seed1.mat')); l = dir(fullfile(runs, '20261231_105656*seed1.mat'));
            tc.assumeNotEmpty([w; l], 'saved climbs are not on this machine'); tc.assumeEqual([numel(w) numel(l)], [1 1]);
            out = tempname; mkdir(out); tc.addTeardown(@() rmdir(out, 's'));
            T = compareLegs('up', {fullfile(w.folder, w.name)}, {fullfile(l.folder, l.name)}, 'Out', out);
            for f = ["gait" "force" "torque" "split" "motor"], tc.verifyTrue(isfile(fullfile(out, "up_" + f + ".png")), f); end
            tc.verifyEqual(T.ctrl, ["W"; "L"]);
            tc.verifyEqual(T.share_hip + T.share_thigh + T.share_calf, [100; 100], 'AbsTol', 1e-6);   % shares of one leg
            tc.verifyLessThanOrEqual(T.mu_p95, T.mu_ground + 1e-3);          % friction use cannot pass the ground's
            tc.verifyLessThanOrEqual(T.peak_thigh, [90.5; 100.5]);           % W keeps 90 % of the torque, the motor 100 %
            tc.verifyGreaterThan(T.time_s(1), 2 * T.time_s(2));
        end
    end
end
