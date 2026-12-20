classdef tCupCarry < matlab.unittest.TestCase
    % Cup carrying: the planned cup path (cupPlan) and the arm tracking it on
    % a moving base (armCarry), with a simplified arm simulation.

    properties
        A
        K
        est
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.est = stubData('RobotStateBus');
            tc.A = armTaskParams();
            P = planningParams();
            tc.K = P.cup;
        end
    end

    methods (Test)
        function pathIsSmoothAndReachesTheCarryPosition(tc)
            [~, p, ~, a, est] = plan(tc, 8, @(t) 0.5 * min(t, 1));
            tc.verifyLessThan(max(vecnorm(diff(a) / tc.K.dt, 2, 2)), 8);    % jerk
            tc.verifyLessThan(max(vecnorm(a, 2, 2)), 1.2);
            tc.verifyEqual(p(end, :)' - est.p_WB(:), tc.K.home(:), 'AbsTol', 5e-3);   % no lag at constant speed
        end

        function cupAxisFollowsThePlannedForce(tc)
            [~, ~, q, a] = plan(tc, 4, @(t) 0.5 * min(t, 1));
            for k = 1:20:size(a, 1)
                R = quatToR(q(k, :)');
                f = a(k, :)' + [0; 0; tc.K.g];
                tc.verifyEqual(R(:, 3), f / norm(f), 'AbsTol', 1e-9);
                tc.verifyEqual(det(R), 1, 'AbsTol', 1e-9);
            end
        end

        function unfoldingDoesNotSwingTheBaseJoint(tc)
            % standing, base 3 mm off sideways: the wrist passes over joint 1
            est = tc.est; est.q_WB = [1; 0; 0; 0]; est.w_B = zeros(3, 1);
            est.v_WB = zeros(3, 1); est.a_WB = zeros(3, 1); est.p_WB = [0; 0; 0.55];
            q = [0; 0.05; -0.05; 0; 0; 0];
            cp = cupPlanInit(); ee = stubData('EeRefBus'); cmd = stubData('ActuatorCmdBus');
            sc = armTaskInit(); sc = sc.carry;
            w1 = 0;
            for k = 1:2000
                t = (k - 1) * 0.002;
                est.q(13:18) = q;
                est.p_tcp = est.p_WB + armFk(q);
                if mod(k - 1, 10) == 0
                    [ee, cp] = cupPlan(cp, t, est, [0; 0; 0.55], zeros(3, 1), 0, 0, 0, tc.K, ee);
                end
                if k == 50, est.p_WB(2) = 0.003; end
                [cmd, sc] = armCarry(sc, t, cmd, est, ee, tc.A, 0.002);
                q = cmd.q_des(13:18);
                w1 = max(w1, abs(cmd.qd_des(13)));
            end
            tc.verifyLessThan(w1, 0.3);
            tc.verifyEqual(armFk(q), tc.K.home(:) - [0; 0.003; 0], 'AbsTol', 5e-3);
        end

        function reachesTheCarryPositionOnTheStairs(tc)
            % body pitched 33 deg nose up (climb) and nose down (descent):
            % cup upright, wrist away from the joint 1 axis and the joint stops
            A = tc.A;
            for pitch = deg2rad([-33 0 33])
                rot = @(a) [cos(a) 0 -sin(a); 0 1 0; sin(a) 0 cos(a)];
                Ry = rot(pitch);
                pB = Ry' * rot(A.carry.k_pitch * pitch) * tc.K.home(:);
                q = tc.K.q_home(:);
                for i = 1:200, [q, ~, err] = armIkStep(q, pB, Ry', zeros(3, 1), zeros(3, 1), A.tcp, 2); end
                tc.verifyLessThan(err, [1e-3; 1e-3]);
                tc.verifyGreaterThan(min([q - A.q_min; A.q_max - q]), deg2rad(20));
                [p, R] = armFk(q);
                w = p - (A.carry.l_wrist + A.tcp(1)) * R(:, 1);
                tc.verifyGreaterThan(w(1) - 0.05, A.carry.r_sing);
            end
        end

        function cupIsCarriedFurtherAheadNoseDown(tc)
            % body 30 deg nose down and shifted 0.17 m towards the cup, as at
            % 16.8 s on S17 down (seed 19): the wrist came within 0.085 m of
            % the joint 1 axis. Nose up (climb) nothing changes.
            A = tc.A; K0 = tc.K; K0.fwd_dn = 0; rw = zeros(1, 2); Ks = {tc.K, K0};
            for j = 1:2
                off = settledOffset(tc, deg2rad(-30), Ks{j}) - [0.17; 0; 0];
                Ry = [cosd(30) 0 sind(30); 0 1 0; -sind(30) 0 cosd(30)];
                q = tc.K.q_home(:);
                for i = 1:200, [q, ~, err] = armIkStep(q, Ry' * off, Ry', zeros(3, 1), zeros(3, 1), A.tcp, 2); end
                tc.verifyLessThan(err, [1e-3; 1e-3]);
                [p, R] = armFk(q);
                rw(j) = norm(p(1:2) - (A.carry.l_wrist + A.tcp(1)) * R(1:2, 1) - [0.05; 0]);
            end
            tc.verifyGreaterThan(rw(1), rw(2) + 0.06);
            tc.verifyEqual(settledOffset(tc, deg2rad(30), tc.K), settledOffset(tc, deg2rad(30), K0));
        end
        function pitchRampDoesNotStepTheTiltRate(tc)
            % the planner's pitch ramps at 0.5 rad/s, on and off
            est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
            est.q(13:18) = tc.K.q_home(:);
            est.p_tcp = est.p_WB + armFk(est.q(13:18));
            cp = cupPlanInit(); ee = stubData('EeRefBus'); w = zeros(3, 300);
            for k = 1:300
                pitch = min(max((k - 200) * 0.01, 0), 0.4);
                [ee, cp] = cupPlan(cp, (k - 1) * 0.02, est, est.p_WB, zeros(3, 1), 0, 0, pitch, tc.K, ee);
                w(:, k) = ee.twist(4:6);
            end
            tc.verifyLessThan(max(vecnorm(diff(w(:, 150:end), 1, 2))), 0.2);
        end

        function jointsAreLooseAroundStepsOnly(tc)
            % landing planned at 1 s; afterwards the planner gives the next one
            C = tc.A.carry; est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
            est.q(13:18) = tc.K.q_home(:);
            ee = stubData('EeRefBus'); ee.p = est.p_WB + tc.K.home(:); ee.q = [1; 0; 0; 0];
            cmd = stubData('ActuatorCmdBus');
            sc = armTaskInit(); sc = sc.carry;
            t = (0.9:0.002:1.2)'; g = zeros(size(t));
            for k = 1:numel(t)
                fh = struct('t_liftoff', 1e9 * ones(4, 1), 't_touchdown', [1 + 5 * (t(k) > 1); 1e9; 1e9; 1e9]);
                [cmd, sc] = armCarry(sc, t(k), cmd, est, ee, tc.A, 0.002, fh);
                g(k) = cmd.kp(13) / C.kp(1);
                tc.verifyEqual(cmd.kd(13:18), g(k) * C.kd, 'AbsTol', 1e-9);
            end
            in = t > 1 - C.t_pre + 1e-6 & t < 1 + C.t_post - 1e-6;
            tc.verifyEqual(g(in), C.g_soft * ones(nnz(in), 1), 'AbsTol', 1e-9);
            tc.verifyEqual(g(t < 1 - C.t_pre - 1e-6), ones(nnz(t < 1 - C.t_pre - 1e-6), 1));
            tc.verifyEqual(g(end), 1);
        end

        function jointsStayStiffAtLiftoff(tc)
            est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
            est.q(13:18) = tc.K.q_home(:);
            ee = stubData('EeRefBus'); ee.p = est.p_WB + tc.K.home(:); ee.q = [1; 0; 0; 0];
            cmd = stubData('ActuatorCmdBus'); sc = armTaskInit(); sc = sc.carry;
            fh = struct('t_liftoff', [1; 1e9; 1e9; 1e9], 't_touchdown', 1e9 * ones(4, 1));
            for t = 0.9:0.002:1.2
                [cmd, sc] = armCarry(sc, t, cmd, est, ee, tc.A, 0.002, fh);
                tc.verifyEqual(cmd.kp(13:18), tc.A.carry.kp, 'AbsTol', 1e-9);
            end
        end

        function looseJointsKeepTheTorqueTheyHeld(tc)
            % joints 30 mrad behind their targets: the torque must not drop
            % when the gains do, nor jump when they come back
            est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
            est.v_WB = zeros(3, 1); est.w_B = zeros(3, 1); est.a_WB = zeros(3, 1);
            est.q(13:18) = tc.K.q_home(:); est.qd(13:18) = 0;
            [p0, R0] = armFk(est.q(13:18));
            ee = stubData('EeRefBus'); ee.p = est.p_WB(:) + p0; ee.q = rotToQuat(R0);
            ee.twist = zeros(6, 1); ee.acc = zeros(size(ee.acc));
            cmd = stubData('ActuatorCmdBus'); sc = armTaskInit(); sc = sc.carry;
            t = (0.9:0.002:1.2)'; u = zeros(numel(t), 6); g = zeros(size(t));
            fh = struct('t_liftoff', 1e9 * ones(4, 1), 't_touchdown', [1; 1e9; 1e9; 1e9]);
            for k = 1:numel(t)
                if k == 2, est.q(13:18) = tc.K.q_home(:) - 0.03; end
                [cmd, sc] = armCarry(sc, t(k), cmd, est, ee, tc.A, 0.002, fh);
                u(k, :) = cmd.tau_ff(13:18) + cmd.kp(13:18) .* (cmd.q_des(13:18) - est.q(13:18)) + cmd.kd(13:18) .* cmd.qd_des(13:18);
                g(k) = cmd.kp(13) / tc.A.carry.kp(1);
            end
            w = t > 0.97;
            tc.verifyEqual(min(g(w)), tc.A.carry.g_soft, 'AbsTol', 1e-9);
            tc.verifyLessThan(max(u(w, :)) - min(u(w, :)), 0.05);
        end

        function newReferenceSamplesDoNotStepTheJointSpeeds(tc)
            % the planned tilt rate steps from one 50 Hz sample to the next
            est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
            est.v_WB = zeros(3, 1); est.w_B = zeros(3, 1); est.a_WB = zeros(3, 1);
            est.q(13:18) = tc.K.q_home(:); est.qd(13:18) = 0;
            [p0, R0] = armFk(est.q(13:18));
            ee = stubData('EeRefBus'); ee.p = est.p_WB(:) + p0; ee.q = rotToQuat(R0);
            ee.twist = zeros(6, 1); ee.acc = zeros(size(ee.acc));
            cmd = stubData('ActuatorCmdBus'); sc = armTaskInit(); sc = sc.carry;
            qd = zeros(6, 100);
            for k = 1:100
                if k == 51, ee.p(1) = ee.p(1) + 1e-5; ee.twist(5) = 0.1; end
                [cmd, sc] = armCarry(sc, (k - 1) * 0.002, cmd, est, ee, tc.A, 0.002);
                qd(:, k) = cmd.qd_des(13:18);
            end
            tc.verifyLessThan(max(abs(diff(qd(:, 40:75), 1, 2)), [], 'all'), 0.03);
            tc.verifyGreaterThan(max(abs(qd(:, 65))), 0.05);      % and the new rate is reached
        end

        function baseCouplingMatchesTheRobotModel(tc)
            % armMass against the full robot's mass matrix (rigidBodyTree)
            rb = b2z1Tree('floating');
            [~, idx] = b2z1JointMap(rb);
            q = homeConfiguration(rb);
            q(1:7) = [1 0 0 0 0 0 0]';
            qa = [0.3; 1.2; -0.7; -0.4; 0.2; 0.1];
            q(idx(13:18)) = qa;
            Mf = massMatrix(rb, q);
            v = idx(13:18) - 1;              % velocity index: the quaternion has one more entry
            [M, B] = armMass(qa, 0, zeros(3, 1));
            tc.verifyEqual(M, Mf(v, v), 'AbsTol', 2e-3);
            tc.verifyEqual(B(:, 4:6), Mf(v, 1:3), 'AbsTol', 5e-3);
            tc.verifyEqual(B(:, 1:3), Mf(v, 4:6), 'AbsTol', 5e-3);
            g = [0.5; -1; -9.7];
            C = tc.A.carry;
            [~, B] = armMass(qa, C.pay_mass, C.pay_com);
            tc.verifyEqual(-B(:, 1:3) * g, armGravity(qa, g, C.pay_mass, C.pay_com), 'AbsTol', 1e-9);
        end

        function cupStaysStillOnABouncingBase(tc)
            % body motion like a trot: bounce, sway, roll and pitch
            [eP, tilt, tau] = simArm(tc, 6);
            tc.verifyLessThan(rms(eP), 0.005);
            tc.verifyLessThan(rms(tilt), deg2rad(1));
            tc.verifyLessThan(max(abs(tau), [], 1), [30 60 30 30 30 30]);
        end
    end
end

function off = settledOffset(tc, pitch, K)
% Cup offset from a standing base (world axes) after 8 s at this pitch.
est = tc.est; est.q_WB = [1; 0; 0; 0]; est.p_WB = [0; 0; 0.55];
est.q(13:18) = tc.K.q_home(:);
est.p_tcp = est.p_WB + armFk(est.q(13:18));
cp = cupPlanInit(); ee = stubData('EeRefBus');
for k = 1:400
    [ee, cp] = cupPlan(cp, (k - 1) * 0.02, est, est.p_WB, zeros(3, 1), 0, 0, pitch, K, ee);
end
off = ee.p(:) - est.p_WB;
end
function [ee, p, q, a, est] = plan(tc, T, vx)
est = tc.est;
est.p_WB = [0; 0; 0.55]; est.q_WB = [1; 0; 0; 0];
est.q(13:18) = [0; 0.05; -0.05; 0; 0; 0];
est.p_tcp = est.p_WB(:) + armFk(est.q(13:18));
c = cupPlanInit();
tpl = stubData('EeRefBus');
n = round(T / tc.K.dt);
p = zeros(n, 3); q = zeros(n, 4); a = zeros(n, 3);
for k = 1:n
    t = (k - 1) * tc.K.dt;
    v = [vx(t); 0; 0];
    est.p_WB = est.p_WB(:) + v * tc.K.dt;
    [ee, c] = cupPlan(c, t, est, est.p_WB(:), v, 0, 0, 0, tc.K, tpl);
    p(k, :) = ee.p'; q(k, :) = ee.q'; a(k, :) = ee.acc(1:3)';
end
end

function [eP, tilt, tau] = simArm(tc, T)
% Arm on a prescribed base motion: M(q) qdd = tau - gravity/base
% acceleration - friction, joint PD at the motor (substeps). Coriolis terms
% are left out.
A = tc.A; C = A.carry; dt = 0.002; ns = 4; h = dt / ns;
est = tc.est; cp = cupPlanInit(); ee = stubData('EeRefBus'); cmd = stubData('ActuatorCmdBus');
sc = armTaskInit(); sc = sc.carry;
q = [0; 0.05; -0.05; 0; 0; 0]; qd = zeros(6, 1);
n = round(T / dt);
eP = nan(n, 1); tilt = nan(n, 1); tau = zeros(n, 6);
pRef = [0; 0; 0.55];
for k = 1:n
    t = (k - 1) * dt;
    [pB, vB, aB, RB, wB] = base(t);
    [~, ~, ~, ~, w2] = base(t + 1e-5);
    al = (w2 - wB) / 1e-5;
    est.p_WB = pB; est.v_WB = vB; est.a_WB = aB; est.q_WB = rotToQuat(RB); est.w_B = wB;
    est.q(13:18) = q; est.qd(13:18) = qd;
    [pT, RT] = armFk(q);
    est.p_tcp = pB + RB * pT;
    if mod(k - 1, 10) == 0
        [ee, cp] = cupPlan(cp, t, est, pRef, zeros(3, 1), 0, 0, 0, tc.K, ee);
    end
    [cmd, sc] = armCarry(sc, t, cmd, est, ee, A, dt);
    if t > 3
        eP(k) = norm(est.p_tcp - ee.p);
        Rd = quatToR(ee.q);
        tilt(k) = acos(min(max(Rd(:, 3)' * (RB * RT(:, 3)), -1), 1));
    end
    [M, B] = armMass(q, C.pay_mass, C.pay_com);
    M = M + diag(A.rotor);
    g = B * [RB' * (aB + [0; 0; 9.81]); al];
    for j = 1:ns
        u = cmd.tau_ff(13:18) + cmd.kp(13:18) .* (cmd.q_des(13:18) - q) + cmd.kd(13:18) .* (cmd.qd_des(13:18) - qd);
        qdd = M \ (u - g - A.b_visc .* qd - A.tau_coul .* tanh(qd / 0.02));
        qd = qd + h * qdd;
        q = q + h * qd;
    end
    tau(k, :) = u';
end
eP = eP(~isnan(eP)); tilt = tilt(~isnan(tilt));
end

function [p, v, a, R, w] = base(t)
% 1 cm bounce at 4 Hz, 1.5 cm sway at 2 Hz, 2 deg roll and pitch at 2 and 4 Hz
W = 2 * pi * [2; 4];
p = [0; 0.015 * sin(W(1) * t); 0.55 + 0.01 * sin(W(2) * t)];
v = [0; 0.015 * W(1) * cos(W(1) * t); 0.01 * W(2) * cos(W(2) * t)];
a = [0; -0.015 * W(1)^2 * sin(W(1) * t); -0.01 * W(2)^2 * sin(W(2) * t)];
m = deg2rad(2);
r = m * sin(W(1) * t); e = m * sin(W(2) * t);
Rx = [1 0 0; 0 cos(r) -sin(r); 0 sin(r) cos(r)];
Ry = [cos(e) 0 sin(e); 0 1 0; -sin(e) 0 cos(e)];
R = Ry * Rx;
w = [m * W(1) * cos(W(1) * t); 0; 0] + Rx' * [0; m * W(2) * cos(W(2) * t); 0];
end