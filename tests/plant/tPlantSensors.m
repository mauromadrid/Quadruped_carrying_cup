classdef tPlantSensors < matlab.unittest.TestCase
%TPLANTSENSORS Cup accelerometer of the plant (plantSensors.m).
    methods (Test)
        function cupAccelerometerKeepsSpeedChange(tc)
            % Jolts between two samples must not add up to a motion that is not
            % there: the readings times the sample time give the speed change.
            P = plantParams(); P.noise_on = false;
            clear plantSensors
            f = 487; A = 0.05; h = P.dt_ctrl; n = 500; v = @(t) [0.2 * t + A * sin(2 * pi * f * t); 0; 0];
            acc = zeros(3, n); point = zeros(3, n);
            for k = 1:n
                t = k * h; a = [0.2 + A * 2 * pi * f * cos(2 * pi * f * t); 0; 0]; point(:, k) = a;
                cup = [1; 0; 0; 0; zeros(3, 1); v(t); zeros(3, 1); a];
                s = plantSensors(t, zeros(19, 1), zeros(19, 1), zeros(19, 1), [1; 0; 0; 0; zeros(6, 1)], zeros(12, 1), cup, P);
                acc(:, k) = s.cup_imu_acc;
            end
            tc.verifyEqual(cumsum(acc(1, 2:end)) * h, arrayfun(@(k) [1 0 0] * (v(k * h) - v(h)), 2:n), 'AbsTol', 1e-9);
            tc.verifyEqual(acc(3, :), P.g * ones(1, n), 'AbsTol', 1e-9);
            tc.verifyGreaterThan(max(abs(cumsum(point(1, 2:end)) * h - 0.2 * h * (1:n - 1))), 0.5);      % what single values gave
            clear plantSensors
        end
    end
end
