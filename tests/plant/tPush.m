classdef tPush < matlab.unittest.TestCase
    %TPUSH A push on the trunk (FaultBus.push_wrench) reaches the mechanics with
    %   the right size and direction, and test_inputs follows cfg.push.

    methods (Test)
        function pushChangesTheSpeedByImpulseOverMass(tc)
            T = 0.02; F = [0; 1000; 0];
            old = cd(projectRoot()); restore = onCleanup(@() cd(old));
            h = plantHarness(standCmd()); close = onCleanup(@() close_system(h, 0));
            ws = get_param(h, 'ModelWorkspace');
            [v0, m, on0] = finalSpeed(h, T);
            f = ws.getVariable('FLT'); f.push_wrench(:) = [F; 0; 0; 0]; ws.assignin('FLT', f);
            [v1, ~, on1] = finalSpeed(h, T);
            tc.log(1, sprintf('speed change %s m/s, expected %s', mat2str(v1 - v0, 3), mat2str(F' * T / m, 3)));
            % the 2 ms input filter still holds back 2 ms of the push at its end
            tc.verifyEqual(v1(2) - v0(2), F(2) * (T - 0.002) / m, 'RelTol', 0.06);
            tc.verifyLessThan(abs(v1(1) - v0(1)), 0.02);
            tc.verifyFalse(on0); tc.verifyTrue(on1);
        end

        function scheduleAddsTheActivePushes(tc)
            cfg = defaultCfg(); cfg.push = [0.01 0.02 0 50 0 0 0 0; 0.02 0.03 10 0 0 0 0 5];
            in = makeSimInput(cfg);
            in = in.setModelParameter('StopTime', '0.08');
            v = in.Variables(strcmp({in.Variables.Name}, 'S_push')).Value;
            tc.verifyEqual(v(1:2, :), cfg.push); tc.verifyEqual(v(3:end, :), zeros(8, 8));
            load_system('test_inputs'); ws = get_param('test_inputs', 'ModelWorkspace');
            keep = ws.getVariable('S_push'); undo = onCleanup(@() close_system('test_inputs', 0));
            ws.assignin('S_push', v);
            o = sim('test_inputs', 'StopTime', '0.08', 'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout', 'ReturnWorkspaceOutputs', 'on');
            w = o.yout{2}.Values.push_wrench;                  % root port 2: faults
            d = w.Data; if size(d, 2) ~= 6, d = squeeze(d)'; end
            at = @(t) d(find(w.Time >= t - 1e-9, 1), :);
            tc.verifyEqual(at(0.005), zeros(1, 6));
            tc.verifyEqual(at(0.015), [0 50 0 0 0 0]);
            tc.verifyEqual(at(0.025), [10 50 0 0 0 5]);
            tc.verifyEqual(at(0.035), [10 0 0 0 0 5]);
            tc.verifyEqual(at(0.06), zeros(1, 6));
            tc.verifyEqual(keep, zeros(10, 8));               % the saved model pushes nothing
        end
    end
end

function [v, m, on] = finalSpeed(h, T)
o = sim(h, 'StopTime', num2str(T));
g = o.logsout.get('gt').Values;
c = g.state.com_W; n = numel(c.Time); d = squeeze(c.Data); if size(d, 2) ~= 3, d = d'; end
v = (d(n, :) - d(n - 2, :)) / (c.Time(n) - c.Time(n - 2));
p = o.logsout.get('plant_mass'); if isempty(p), m = srbdInertia(); else, m = double(p.Values.Data(1)); end
on = any(g.push_active.Data(:));
end
