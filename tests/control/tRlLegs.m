classdef tRlLegs < matlab.unittest.TestCase
    % Learned leg controller (rlLegs, rlCup): same outputs as the trained policy in
    % Python, hand-over, stop at the goal, cup reference still while the arm unfolds.
    properties
        P
        F
    end
    methods (TestClassSetup)
        function setup(tc)
            tc.P = rlLegsParams();
            tc.F = load(fullfile(projectRoot(), 'models', 'rl', 'stairPolicy.mat'));
        end
    end
    methods
        function [est, m, st, cmd, s] = start(tc)
            f = tc.F; est = stubData('RobotStateBus'); est.contact(:) = true;
            est.p_WB = f.ref_p(:); est.q_WB = f.ref_q(:); est.v_WB = f.ref_v(:); est.w_B = f.ref_w(:);
            est.q(1:12) = f.ref_j(:); est.qd(1:12) = f.ref_jd(:); est.p_feet(:) = 0; est.p_feet(3, :) = tc.P.r_foot;
            m = stubData('MissionCmdBus'); m.mode = MissionMode.WALK; m.gait = GaitType.LEARNED; m.goal_pose = [3; 0; 0.55; 0];
            st = stubData('StairModelBus'); n = 6; st.detected = true; st.n_steps = int32(n); st.direction = [1; 0];
            st.riser_h(1:n) = 0.17; st.tread_d(1:n) = 0.28; st.landing_z = [0; 1.02]; st.width = 1.2;
            for k = 1:n, st.nosing(:, :, k) = [1 + 0.28 * (k - 1), 1 + 0.28 * (k - 1); 0.6, -0.6; 0.17 * k, 0.17 * k]; end
            cmd = stubData('ActuatorCmdBus'); cmd.q_des(:) = 7; s = rlLegsInit(stubData('EeRefBus')); s.go = true;
        end
    end
    methods (Test)
        function sameOutputAsInTraining(tc)
            [est, m, st, cmd, s] = tc.start(); p = tc.P; p.v(:) = 0.4;
            [cmd, s] = rlLegs(s, 1, cmd, est, m, st, p);
            tc.verifyEqual(s.a, double(tc.F.ref_a(:)), 'AbsTol', 1e-4);
            tc.verifyEqual(cmd.q_des(1:12), p.qs + 0.25 * s.a, 'AbsTol', 1e-12);
            tc.verifyEqual(cmd.q_des(13:18), 7 * ones(6, 1));               % the arm is left alone
            a = s.a; est.q(1) = est.q(1) + 0.1;
            [~, s] = rlLegs(s, 1.01, cmd, est, m, st, p); tc.verifyEqual(s.a, a);     % held between network steps
            [~, s] = rlLegs(s, 1.02, cmd, est, m, st, p); tc.verifyNotEqual(s.a, a);
        end
        function sameOutputAsInTrainingBackward(tc)
            f = load(fullfile(projectRoot(), 'models', 'rl', 'stairPolicyDown.mat')); p = tc.P; p.v(:) = 0.3;
            [est, m, st, cmd, s] = tc.start(); m.goal_pose = [0.3; 0; 0.55; 0];
            est.p_WB = f.ref_p(:); est.q_WB = f.ref_q(:); est.v_WB = f.ref_v(:); est.w_B = f.ref_w(:);
            est.q(1:12) = f.ref_j(:); est.qd(1:12) = f.ref_jd(:);
            [~, s] = rlLegs(s, 1, cmd, est, m, st, p);
            tc.verifyEqual(s.k, 2); tc.verifyEqual(s.a, double(f.ref_a(:)), 'AbsTol', 1e-4);
        end
        function takesOverOnlyWhenReady(tc)
            [est, m, st, cmd, s] = tc.start(); q = cmd.q_des;
            s.go = false; [c, s] = rlLegs(s, 1, cmd, est, m, st, tc.P); tc.verifyEqual(c.q_des, q);
            s.go = true; m.gait = GaitType.CRAWL; [c, s] = rlLegs(s, 1, cmd, est, m, st, tc.P); tc.verifyEqual(c.q_des, q);
            m.gait = GaitType.LEARNED; [c, s] = rlLegs(s, 1, cmd, est, m, st, tc.P); tc.verifyNotEqual(c.q_des, q); tc.verifyTrue(s.on);
        end
        function givesTheLegsBackSmoothly(tc)
            [est, m, st, cmd, s] = tc.start(); cmd.tau_ff(1:12) = 10; cmd.kp(:) = 20; cmd.kd(:) = 1;
            [c1, s] = rlLegs(s, 1, cmd, est, m, st, tc.P);
            m.gait = GaitType.CRAWL;
            [c2, s] = rlLegs(s, 1.002, cmd, est, m, st, tc.P); tc.verifyFalse(s.on);
            tc.verifyEqual(c2.q_des, c1.q_des, 'AbsTol', 1e-9); tc.verifyEqual(c2.kp, c1.kp, 'AbsTol', 1e-9);
            c3 = rlLegs(s, 1.002 + tc.P.t_blend / 2, cmd, est, m, st, tc.P); tc.verifyEqual(c3.tau_ff(1:12), 5 * ones(12, 1), 'AbsTol', 1e-6);
            c4 = rlLegs(s, 1.002 + tc.P.t_blend, cmd, est, m, st, tc.P); tc.verifyEqual(c4, cmd);
        end
        function anyLaneHeading(tc)
            % the same scene turned by 90 deg and shifted gives the same joint targets
            [est, m, st, cmd, s] = tc.start(); [~, a] = rlLegs(s, 1, cmd, est, m, st, tc.P);
            Rz = [0 -1 0; 1 0 0; 0 0 1]; d = [2; -1; 0]; c = sqrt(0.5); q = est.q_WB;
            est.p_WB = Rz * est.p_WB + d; est.v_WB = Rz * est.v_WB; est.p_feet = Rz * est.p_feet + d;
            est.q_WB = c * [q(1) - q(4); q(2) - q(3); q(3) + q(2); q(4) + q(1)];
            m.goal_pose = [Rz * m.goal_pose(1:3) + d; pi / 2]; st.direction = [0; 1];
            for k = 1:10, st.nosing(:, :, k) = Rz * st.nosing(:, :, k) + d; end
            [~, b] = rlLegs(s, 1, cmd, est, m, st, tc.P); tc.verifyEqual(b.a, a.a, 'AbsTol', 1e-9);
        end
        function cupReferenceStillWhileUnfolding(tc)
            [est, ~, ~, ~, s] = tc.start(); ee = stubData('EeRefBus'); ee.task = EeTask.CARRY_CUP;
            fh = stubData('FootholdPlanBus'); est.q(13:18) = 0; x0 = est.p_WB;
            for t = 0:0.02:2
                est.p_WB = x0 + [0; 0.005 * sin(6 * t); 0]; [~, ~, s] = rlCup(s, t, est, ee, fh, tc.P);
            end
            tc.verifyFalse(s.go); tc.verifyEqual(s.x(1:3), x0, 'AbsTol', 1e-12);
            for t = 2.02:0.02:6, est.p_WB = x0 + [0.2 * (t - 2.02); 0; 0]; [e, ~, s] = rlCup(s, t, est, ee, fh, tc.P); end
            tc.verifyTrue(s.go); tc.verifyEqual(s.x(1), est.p_WB(1), 'AbsTol', 0.02); tc.verifyGreaterThan(e.twist(1), 0.1);
        end
        function cupMovesOverToThePlanAfterTheStairs(tc)
            [est, ~, ~, ~, s] = tc.start(); ee = stubData('EeRefBus'); ee.task = EeTask.CARRY_CUP;
            fh = stubData('FootholdPlanBus'); s.go = false; est.q(13:18) = 0;
            for t = 0:0.02:4, [a, ~, s] = rlCup(s, t, est, ee, fh, tc.P); end
            s.on = true; [a, ~, s] = rlCup(s, 4.02, est, ee, fh, tc.P); s.on = false;
            ee.p = a.p - [0.1; -0.05; 0.2]; ee.q = a.q; k = 0; p = zeros(3, 200); v = p;
            for t = 4.04:0.02:8, k = k + 1; [e, ~, s] = rlCup(s, t, est, ee, fh, tc.P); p(:, k) = e.p(:); v(:, k) = e.twist(1:3); end
            p = p(:, 1:k); v = v(:, 1:k);
            tc.verifyEqual(p(:, 1), a.p(:), 'AbsTol', 1e-9); tc.verifyEqual(p(:, end), ee.p(:), 'AbsTol', 1e-12);
            tc.verifyEqual(diff(p, 1, 2) / 0.02, (v(:, 1:end-1) + v(:, 2:end)) / 2, 'AbsTol', 2e-3);
            ee.p = ee.p + 0.3; e = rlCup(s, 8.02, est, ee, fh, tc.P); tc.verifyEqual(e, ee);      % the put-down reaches the arm
        end
        function noCupPassesThePlanOn(tc)
            [est, ~, ~, ~, s] = tc.start(); ee = stubData('EeRefBus'); fh = stubData('FootholdPlanBus'); s.go = false;
            [e, f, s] = rlCup(s, 0, est, ee, fh, tc.P); tc.verifyEqual(e, ee); tc.verifyEqual(f, fh); tc.verifyTrue(s.go);
        end
    end
end
