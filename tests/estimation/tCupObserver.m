classdef tCupObserver < matlab.unittest.TestCase
    % Unit tests of the cup observer (models/estimation/cupStep.m) against
    % the plant's slosh model (plantSlosh.m).

    properties
        E
        P
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.E = estimationParams();
            tc.P = plantParams();
            tc.P.cup.held = true;
        end
    end

    methods (Test)
        function sameModelAsThePlant(tc)
            tc.verifyEqual(tc.E.cup.wn, tc.P.cup.wn, 'RelTol', 1e-12);
            tc.verifyEqual(tc.E.cup.freeboard, tc.P.cup.freeboard);
        end

        function followsThePlantSlosh(tc)
            % cup rolling, pitching and accelerating near the slosh frequency
            T = 3;
            o = ode45(@(t, x) plantSlosh(x, motion(t), tc.P), [0 T], zeros(4, 1), ...
                odeset('RelTol', 1e-9, 'AbsTol', 1e-11, 'MaxStep', 5e-3));
            [t, C] = observe(tc, T);
            X = deval(o, t);
            psi = X(1:2, :)';
            rate = zeros(numel(t), 2);
            for k = 1:numel(t)
                cup = motion(t(k)); Rc = quatToR(cup(1:4));
                rate(k, :) = (X(3:4, k) - Rc(:, 1:2)' * cup(11:13))';
            end
            tc.assertGreaterThan(max(abs(psi(:))), 0.05);       % the case does slosh
            tc.verifyEqual(vertcat(C.ang), psi, 'AbsTol', 1e-3);
            tc.verifyEqual(vertcat(C.rate), rate, 'AbsTol', 2e-2);
        end

        function worksForAPickedUpCup(tc)
            % mission: the cup is not in the hand at the start; the arm torques tell when it is
            [s, est] = still(tc); s.holding = false; est.held_object = ObjectId.NONE; o = cupInit();
            [o, c] = cupStep(o, s, est, tc.E); tc.verifyFalse(logical(c.active));
            est.held_object = ObjectId.CUP;
            for k = 1:50, s.cup_imu_acc = [1; 0; 9.81]; [o, c] = cupStep(o, s, est, tc.E); end
            tc.verifyTrue(logical(c.active)); tc.verifyGreaterThan(norm(c.slosh_ang), 0.01);
            est.held_object = ObjectId.NONE; [~, c] = cupStep(o, s, est, tc.E);
            tc.verifyFalse(logical(c.active)); tc.verifyEqual(c.slosh_rate, zeros(2, 1));
        end

        function startErrorDecaysWithTheDamping(tc)
            % cup at rest, observer started 0.1 rad wrong
            [s, est] = still(tc);
            o = cupInit();
            [o, ~] = cupStep(o, s, est, tc.E);
            o.psi = [0.1; 0];
            n = round(5 / tc.E.dt);
            a = zeros(n, 1);
            for k = 1:n
                [o, c] = cupStep(o, s, est, tc.E);
                a(k) = c.slosh_ang(1);
            end
            late = max(abs(a(end - 200:end)));
            tau = 1 / (tc.E.cup.zeta * tc.E.cup.wn);
            tc.verifyEqual(late, 0.1 * exp(-(5 - 0.2) / tau), 'RelTol', 0.15);
        end

        function tiltedCupStartsWithLevelWater(tc)
            % cup tilted 10 deg about x and still: water level in W
            [s, est] = still(tc);
            a = deg2rad(10);
            Rc = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
            s.cup_imu_acc = Rc' * [0; 0; tc.E.g];
            est.q_tcp = [cos(a / 2); sin(a / 2); 0; 0];
            o = cupInit();
            for k = 1:50, [o, c] = cupStep(o, s, est, tc.E); end
            tc.verifyEqual(c.slosh_ang, [-a; 0], 'AbsTol', 1e-9);
            tc.verifyEqual(c.waiter_err, a, 'AbsTol', 1e-9);
            tc.verifyEqual(c.f_spec_cup, [0; 0; tc.E.g], 'AbsTol', 1e-9);
            tc.verifyEqual(c.wall_rise_est, tc.E.cup.R * tan(a), 'AbsTol', 1e-9);
        end

        function startInFreeFallIsLevel(tc)
            % first sample in free fall, accelerometer pointing anywhere
            [s, est] = still(tc);
            s.cup_imu_acc = [0.03; -0.05; 0.004];
            [~, c] = cupStep(cupInit(), s, est, tc.E);
            tc.verifyEqual(c.slosh_ang, zeros(2, 1), 'AbsTol', 1e-12);
            tc.verifyEqual(c.spill_margin_est, 1, 'AbsTol', 1e-12);
        end

        function emptyGripper(tc)
            [s, est] = still(tc);
            s.holding = false;
            [o, c] = cupStep(cupInit(), s, est, tc.E);
            tc.verifyFalse(o.init);
            tc.verifyFalse(c.active);
            tc.verifyEqual(c.spill_margin_est, 1);
        end
    end
end

function [t, C] = observe(tc, T)
[s, est] = still(tc);
t = 0:tc.E.dt:T;
o = cupInit();
C = repmat(struct('ang', [], 'rate', []), numel(t), 1);
for k = 1:numel(t)
    cup = motion(t(k));
    Rc = quatToR(cup(1:4));
    s.cup_imu_acc = Rc' * (cup(14:16) + [0; 0; tc.P.g]);
    s.cup_imu_gyro = Rc' * cup(11:13);
    [o, c] = cupStep(o, s, est, tc.E);
    C(k).ang = c.slosh_ang'; C(k).rate = c.slosh_rate';
end
end

function cup = motion(t)
% [Q; p; v; w; a]: roll 0.1 sin^2, forward and side acceleration from rest
A = 0.1; W = 6;
th = A * sin(W * t)^2;
thd = A * W * sin(2 * W * t);
cup = [cos(th / 2); sin(th / 2); 0; 0; zeros(6, 1); thd; 0; 0; ...
    0.8 * sin(18 * t); 0.5 * sin(9 * t); 0.6 * sin(12 * t)];
end

function [s, est] = still(tc)
dd = Simulink.data.dictionary.open('interfaces.sldd');
s = Simulink.Bus.createMATLABStruct('SensorBus', [], [1 1], dd);
est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
s.holding = true;
s.cup_imu_acc = [0; 0; tc.E.g];
est.valid = true;
est.q_tcp = [1; 0; 0; 0];
end