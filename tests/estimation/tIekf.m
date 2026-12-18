classdef tIekf < matlab.unittest.TestCase
    % Unit tests of the invariant EKF (iekf*.m): error dynamics, measurement
    % Jacobian and the map to the EKF's error coordinates, each against
    % finite differences of the nonlinear model. Error convention:
    % X_hat = exp(xi) X on SE_6(3), zeta = b_hat - b.

    properties
        E
        s0
        x0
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
            x = ekfInit(s, tc.pose0, tc.E, false);
            x.v = [0.4; 0.1; -0.05];
            x.r = x.r + 0.01 * [1 -2 0.5 1; 0 1 -1 2; 0.5 0 1 -1];
            x.C = expSO3([0.05; -0.03; 0.2]) * x.C;
            x.ba = [0.02; -0.01; 0.03]; x.bg = [0.002; 0.001; -0.003];
            tc.x0 = x;
        end
    end

    methods (Test)
        function predictionMatchesFiniteDifferences(tc)
            E = tc.E;
            s = tc.s0;
            s.imu_acc = [0.8; -0.5; 10.3];
            s.imu_gyro = [0.3; -0.6; 0.9];
            s.qd = zeros(18, 1);
            x = tc.x0;
            x.contact = false(4, 1);                  % no rolling term: pure IMU + world points
            Phi = phiOf(x, s, E);
            x1 = ekfPredict(setP(x), s, E);
            for k = 1:27
                xi = zeros(27, 1); xi(k) = 1e-6;
                xp = ekfPredict(setP(inject(x, xi)), s, E);
                num = boxminusInv(xp, x1) / 1e-6;
                tc.verifyEqual(num, Phi(:, k), 'AbsTol', 5e-5, sprintf('column %d', k));
            end
        end

        function legJacobianIsConstant(tc)
            % truth x, estimate exp(xi) x: z = C_hat y - (r_hat - p_hat) = H xi
            E = tc.E;
            x = tc.x0;
            s = tc.s0;
            x.r = zeros(3, 4);                         % feet consistent with the encoders
            for i = 1:4, x.r(:, i) = x.p + x.C * (legFK(s.q(3*i-2:3*i), i) - E.p_BI); end
            H = zeros(12, 27);
            for i = 1:4
                H(3*i-2:3*i, 7:9) = eye(3);
                H(3*i-2:3*i, 9 + (3*i-2:3*i)) = -eye(3);
            end
            for k = 1:21
                xi = zeros(27, 1); xi(k) = 1e-6;
                xh = inject(x, xi);
                z = zeros(12, 1);
                for i = 1:4
                    z(3*i-2:3*i) = xh.C * (legFK(s.q(3*i-2:3*i), i) - E.p_BI) - (xh.r(:, i) - xh.p);
                end
                tc.verifyEqual(z / 1e-6, H(:, k), 'AbsTol', 1e-5, sprintf('column %d', k));
            end
        end

        function mapToEkfErrorCoordinates(tc)
            x = tc.x0;
            T = iekfToEkf(x);
            for k = 1:27
                xi = zeros(27, 1); xi(k) = 1e-6;
                xh = inject(x, xi);                    % estimate
                num = boxminusEkf(x, xh) / 1e-6;       % true - estimate, EKF convention
                tc.verifyEqual(num, T(:, k), 'AbsTol', 1e-5, sprintf('column %d', k));
            end
        end

        function standsStillAndKeepsYawUncertain(tc)
            % Standing 5 s: the yaw variance must not shrink (unobservable),
            % which a standard EKF can violate.
            E = tc.E;
            x = ekfState0();
            for k = 1:2500
                [x, est, d] = iekfStep(x, tc.s0, tc.pose0, E);
            end
            T = iekfToEkf(x);
            P = T * x.P * T';
            yaw = atan2(2 * (est.q_WB(1) * est.q_WB(4) + est.q_WB(2) * est.q_WB(3)), ...
                1 - 2 * (est.q_WB(3)^2 + est.q_WB(4)^2));
            tc.verifyEqual(yaw, tc.pose0(4), 'AbsTol', 1e-3);
            tc.verifyGreaterThanOrEqual(P(9, 9), E.sig0.yaw^2 * (1 - 1e-6));
            tc.verifyLessThan(d.nis, 16.27);
        end
    end
end

function x = setP(x)
x.P = zeros(27);
end

function x = inject(x, xi)
% estimate = exp(xi) * x on SE_6(3); biases b_hat = b + zeta
R = expSO3(xi(1:3));
J = leftJac(xi(1:3));
x.C = R * x.C;
x.v = R * x.v + J * xi(4:6);
x.p = R * x.p + J * xi(7:9);
for i = 1:4
    k = 9 + (3*i-2:3*i);
    x.r(:, i) = R * x.r(:, i) + J * xi(k);
end
x.bg = x.bg + xi(22:24);
x.ba = x.ba + xi(25:27);
end

function xi = boxminusInv(xa, xb)
% xi with xa = exp(xi) xb, to first order
xi = zeros(27, 1);
xi(1:3) = vee(logm(xa.C * xb.C'));
R = expSO3(xi(1:3));
xi(4:6) = xa.v - R * xb.v;
xi(7:9) = xa.p - R * xb.p;
for i = 1:4
    xi(9 + (3*i-2:3*i)) = xa.r(:, i) - R * xb.r(:, i);
end
xi(22:24) = xa.bg - xb.bg;
xi(25:27) = xa.ba - xb.ba;
end

function dx = boxminusEkf(xt, xh)
% EKF error, true - estimate, C = Exp(dth) C_hat
dx = zeros(27, 1);
dx(1:3) = xt.p - xh.p; dx(4:6) = xt.v - xh.v;
dx(7:9) = vee(logm(xt.C * xh.C'));
dx(10:21) = xt.r(:) - xh.r(:);
dx(22:24) = xt.ba - xh.ba; dx(25:27) = xt.bg - xh.bg;
end

function Phi = phiOf(x, s, E)
Phi = zeros(27);
E.acc_nd = 0; E.gyro_nd = 0; E.acc_rw = 0; E.gyro_rw = 0;
E.foot_rw_stance = 0; E.foot_rw_swing = 0;
for k = 1:27
    x.P = zeros(27); x.P(k, k) = 1;
    xp = iekfPredict(x, s, E);
    Phi(:, k) = xp.P(:, k) / sqrt(max(xp.P(k, k), eps));
end
end

function J = leftJac(phi)
t = norm(phi); S = skew(phi);
if t < 1e-8
    J = eye(3) + 0.5 * S;
else
    J = eye(3) + (1 - cos(t)) / t^2 * S + (t - sin(t)) / t^3 * (S * S);
end
end

function v = vee(S)
v = real([S(3, 2); S(1, 3); S(2, 1)]);
end
