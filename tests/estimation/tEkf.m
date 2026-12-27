classdef tEkf < matlab.unittest.TestCase
    % Unit tests of the base state estimator (models/estimation, error-state
    % EKF): Jacobians against finite differences, observability on a
    % standing robot, and the sensor noise model's statistics.

    properties
        E
        s0      % SensorBus of a robot standing still at the stand pose
        pose0 = [0.3 -0.2 0 0.4];
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.E = estimationParams();
            p = defaultParams();
            s = Simulink.Bus.createMATLABStruct('SensorBus', [], [1 1], ...
                Simulink.data.dictionary.open('interfaces.sldd'));
            s.q = p.robot.q_stand(1:18);
            s.qd = zeros(18, 1);
            s.foot_force = 180 * ones(4, 1);
            s.imu_acc = [0; 0; tc.E.g];
            s.imu_gyro = zeros(3, 1);
            tc.s0 = s;
        end
    end

    methods (Test)
        function initStandsOnTheGround(tc)
            x = ekfInit(tc.s0, tc.pose0, tc.E, false);
            est = ekfOutput(x, tc.s0, tc.E);
            tc.verifyEqual(est.p_WB(1:2), tc.pose0(1:2)', 'AbsTol', 1e-12);
            tc.verifyEqual(est.p_feet(3, :), tc.E.r_foot * ones(1, 4), 'AbsTol', 0.02);
            tc.verifyEqual(mean(est.p_feet(3, :)), tc.E.r_foot, 'AbsTol', 1e-12);
            tc.verifyTrue(all(x.contact));
            yaw = atan2(x.C(2, 1), x.C(1, 1));
            tc.verifyEqual(yaw, tc.pose0(4), 'AbsTol', 1e-12);
        end

        function legJacobianMatchesFiniteDifferences(tc)
            % H from ekfUpdateLegs: one huge-R update gives K ~ 0, so compare
            % H through the innovation change for a small injected error
            E = tc.E;
            x = ekfInit(tc.s0, tc.pose0, E, false);
            x.r = x.r + 0.01 * [1 -2 0.5 1; 0 1 -1 2; 0.5 0 1 -1];   % generic point
            x.C = expSO3([0.05; -0.03; 0.2]) * x.C;
            h = @(x) meas(x, tc.s0, E);
            H = jac(x, tc.s0, E);
            dx0 = 1e-6;
            for k = 1:27
                dx = zeros(27, 1); dx(k) = dx0;
                num = (h(inject(x, dx)) - h(inject(x, -dx))) / (2 * dx0);
                tc.verifyEqual(num, H(:, k), 'AbsTol', 1e-6, sprintf('column %d', k));
            end
        end

        function predictionMatchesFiniteDifferences(tc)
            % Phi from ekfPredict against the propagated difference of two
            % nominal trajectories, one perturbed by a small error dx
            E = tc.E;
            s = tc.s0;
            s.imu_acc = [0.8; -0.5; 10.3];
            s.imu_gyro = [0.3; -0.6; 0.9];
            x = ekfInit(tc.s0, tc.pose0, E, false);
            x.v = [0.4; 0.1; -0.05];
            x.ba = [0.02; -0.01; 0.03]; x.bg = [0.002; 0.001; -0.003];
            x.P = zeros(27);
            Phi = phiOf(x, s, E);
            x1 = ekfPredict(x, s, E);
            for k = [1:9 22:27]
                dx = zeros(27, 1); dx(k) = 1e-6;
                xp = ekfPredict(inject(x, dx), s, E);
                num = boxminus(xp, x1) / 1e-6;
                % 5e-5: Phi keeps the (F dt)^2/2 terms (gyro bias -> velocity), the
                % nominal step integrates v with the start-of-step attitude
                tc.verifyEqual(num(1:9), Phi(1:9, k), 'AbsTol', 5e-5, sprintf('column %d', k));
            end
        end

        function standingObservability(tc)
            % Standing still from a 2 deg roll error. The filter must explain
            % gravity again (tilt + accelerometer bias), but a static robot
            % cannot tell roll from the accelerometer's y bias, so roll only
            % converges to within the bias prior (sigma_ba / g, about 0.3 deg).
            % Yaw and position variance never shrink: unobservable with IMU
            % + legs (design doc, Observability).
            E = tc.E;
            x = ekfInit(tc.s0, tc.pose0, E, false);
            P0 = diag(x.P);
            x.C = expSO3([deg2rad(2); 0; 0]) * x.C;
            for k = 1:2500                                % 5 s
                [x, ~, d] = ekfStep(x, tc.s0, tc.pose0, E);
            end
            fHat = x.C' * [0; 0; E.g] + x.ba;             % predicted specific force at rest
            tc.verifyEqual(fHat, tc.s0.imu_acc, 'AbsTol', 0.01);
            th = vee(logm(x.C * rotZ(tc.pose0(4))'));
            tc.verifyLessThan(abs(th(1)), 2 * E.sig0.ba / E.g);
            tc.verifyLessThan(abs(th(1)), deg2rad(2) / 3);
            P = diag(x.P);
            tc.verifyLessThan(P(7), P0(7));
            tc.verifyGreaterThanOrEqual(P(9), P0(9));
            tc.verifyGreaterThanOrEqual(P(1:3), P0(1:3));
            tc.verifyLessThan(d.nis, 16.27);
        end
        function noiseStatistics(tc)
            p = defaultParams(); N = p.sensors.noise; dt = 0.002;
            n = sensorNoiseInit(7, N);
            ba0 = n.ba;
            s = tc.s0;
            K = 20000;
            A = zeros(3, K); Q = zeros(18, K);
            for k = 1:K
                [sk, n] = sensorNoise(s, n, N, dt);
                A(:, k) = sk.imu_acc - s.imu_acc;
                Q(:, k) = sk.q - s.q;
            end
            tc.verifyEqual(std(diff(A, 1, 2), 0, 2) / sqrt(2), N.acc_nd / sqrt(dt) * ones(3, 1), 'RelTol', 0.05);
            tc.verifyEqual(mean(std(Q, 0, 2)), N.enc, 'RelTol', 0.05);
            tc.verifyNotEqual(ba0, zeros(3, 1));
            n2 = sensorNoiseInit(7, N);
            tc.verifyEqual(n2.ba, ba0);                    % same seed, same bias
        end
    end
end

function y = meas(x, s, E)
y = zeros(12, 1);
for i = 1:4
    y(3*i-2:3*i) = x.C' * (x.r(:, i) - x.p);
end
end

function H = jac(x, s, E)
H = zeros(12, 27);
for i = 1:4
    dr = x.r(:, i) - x.p;
    r = 3*i-2:3*i;
    H(r, 1:3) = -x.C';
    H(r, 7:9) = x.C' * skew(dr);
    H(r, 9 + r) = x.C';
end
end

function x = inject(x, dx)
x.p = x.p + dx(1:3); x.v = x.v + dx(4:6);
x.C = expSO3(dx(7:9)) * x.C;
x.r = x.r + reshape(dx(10:21), 3, 4);
x.ba = x.ba + dx(22:24); x.bg = x.bg + dx(25:27);
end

function dx = boxminus(xa, xb)
dx = zeros(27, 1);
dx(1:3) = xa.p - xb.p; dx(4:6) = xa.v - xb.v;
dx(7:9) = vee(logm(xa.C * xb.C'));
dx(10:21) = xa.r(:) - xb.r(:);
dx(22:24) = xa.ba - xb.ba; dx(25:27) = xa.bg - xb.bg;
end

function Phi = phiOf(x, s, E)
% Phi as ekfPredict builds it, read back column by column: with no process
% noise and P = e_k e_k', the propagated P is c c' with c = Phi(:, k), and
% Phi(k, k) > 0 (Phi is close to I over 2 ms) fixes the sign of c
Phi = zeros(27);
E.acc_nd = 0; E.gyro_nd = 0; E.acc_rw = 0; E.gyro_rw = 0;
E.foot_rw_stance = 0; E.foot_rw_swing = 0;
for k = 1:27
    x.P = zeros(27); x.P(k, k) = 1;
    xp = ekfPredict(x, s, E);
    c = xp.P(:, k) / sqrt(max(xp.P(k, k), eps));
    Phi(:, k) = c;
end
end

function v = vee(S)
v = real([S(3, 2); S(1, 3); S(2, 1)]);
end

function R = rotZ(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end
