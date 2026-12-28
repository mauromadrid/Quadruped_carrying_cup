classdef tTableTennis < matlab.unittest.TestCase
    % Fun task L2 pieces: table and net in the ball model, launcher, strike
    % solution, joint-space swing, ball filter through the bounce, and the
    % whole loop offline (offlineRally).

    methods (TestClassSetup)
        function enums(~)
            stubData('MissionCmdBus'); stubData('GroundTruthBus');
        end
    end

    methods (Static)
        function G = table()
            G = defaultParams().table; G.on = true; G.z = G.h;
        end
        function pad = noPad()
            pad = struct('c', [0; 0; -5], 'n', [0; 0; 1], 'v', zeros(3, 1), 'w', zeros(3, 1), 'radius', 0);
        end
    end

    methods (Test)
        function tableBounce(tc)
            B = defaultParams().ball; G = tc.table();
            x = [G.x0 + 0.5; G.y0; G.z + B.r + 0.002; -2; 0.1; -2; 1];
            [x, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G);
            tc.verifyEqual(ev, 3);
            tc.verifyEqual(x(6), 2 * G.e, 'AbsTol', 0.05);
            tc.verifyEqual(x(4), -2 * G.e_t, 'AbsTol', 0.02);
            % beside the table: no bounce; table off: no bounce
            x = [G.x0 - 0.05; G.y0; G.z + B.r + 0.002; -2; 0; -2; 1];
            [~, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G); tc.verifyEqual(ev, 0);
            G.on = false; x(1) = G.x0 + 0.5;
            [~, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G); tc.verifyEqual(ev, 0);
        end

        function netStopsLowBall(tc)
            B = defaultParams().ball; G = tc.table(); xn = G.x0 + G.len / 2;
            x = [xn - 0.002; G.y0; G.z + 0.10; 4; 0; 0; 1];
            [x, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G);
            tc.verifyEqual(ev, 4); tc.verifyLessThan(x(1), xn);
            x = [xn - 0.002; G.y0; G.z + G.net + 0.05; 4; 0; 0; 1];
            [~, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G); tc.verifyEqual(ev, 0);
        end

        function launchedBallsAreLegal(tc)
            % every speed and aim corner clears the net, bounces once on the near
            % half and passes the aim plane close to the aim point
            p = defaultParams(); G = tc.table(); L = p.launcher;
            for sp = [4 5 6]
                for a = [0 0; -0.1 0.1; 0.1 -0.1]'
                    [v, ok] = launchBall(sp, a);
                    x = [[G.x0; G.y0; G.z] + L.p(:); v; 1]; n = 0; net = false;
                    while x(1) > G.x0 + L.aim_x && x(7) > 0
                        [x, ev] = plantBall(x, 0.002, tc.noPad(), p.ball, 0, G);
                        n = n + (ev == 3); net = net | ev == 4;
                        if ev == 3, tc.verifyLessThan(x(1), G.x0 + G.len / 2); end
                    end
                    tc.verifyEqual(n, 1); tc.verifyFalse(net);
                    tc.verifyEqual(x(2), G.y0 + a(1), 'AbsTol', 0.03);
                    if ok, tc.verifyEqual(x(3), L.aim_yz(2) + a(2), 'AbsTol', 0.07); end
                    tc.verifyEqual(norm(v), sp, 'AbsTol', 1e-9);
                end
            end
        end

        function strikeSendsBallToTarget(tc)
            % the planned blade, applied by the plant's impact law, lands the ball on the target
            P = planningParams(); G = tc.table(); B = P.ball;
            p = [0.45; 0.55; 0.95]; v = [-2.5; 0.05; -0.6]; tgt = [G.x0 + 2.05; G.y0; G.z + B.r];
            r = strikeSolve(p, v, tgt, 0.8, deg2rad(-45), P.ret.q_ready, [0; 0; 0.546], eye(3), P.ret, B);
            tc.assertTrue(r.ok);
            [~, Rq, J] = armFk(r.q, P.ret.tcp + P.ret.offset);
            tc.verifyEqual(J(1:3, :) * r.qd, r.n * r.vpn, 'AbsTol', 1e-3);
            tc.verifyEqual(Rq(:, 3), r.n, 'AbsTol', 0.01);
            pad = struct('c', p - B.r * r.n, 'n', r.n, 'v', r.n * r.vpn, 'w', r.twist(4:6), 'radius', 0.075);
            x = [p - 1e-4 * v + 1e-6 * r.n; v; 1]; ev = 0; k = 0;
            while ev ~= 3 && k < 1000
                [x, ev] = plantBall(x, 0.002, pad, B, 0, G); k = k + 1;
                if ev == 1, pad.radius = 0; end
            end
            tc.verifyEqual(ev, 3);
            tc.verifyEqual(x(1:2), tgt(1:2), 'AbsTol', 0.10);
        end

        function swingArrivesWithTheSpeed(tc)
            A = armTaskParams(); P = planningParams(); G = tc.table();
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0]);
            r = strikeSolve([0.45; 0.55; 0.95], [-2.5; 0.05; -0.6], [G.x0 + 2.05; G.y0; G.z + 0.02], 0.8, deg2rad(-45), P.ret.q_ready, est.p_WB, eye(3), P.ret, P.ball);
            ee = struct('p', r.p, 'q', rotm2quat(r.R)', 'twist', r.twist, 't_hit', 0.5);
            s = armTaskInit().sw; s.init = true; s.q = A.swing.q_ready; vm = 0;
            for k = 0:600
                [s, q, v] = swingRef(s, k * 0.002, 0.002, ee, est, s.q, A);
                vm = max(vm, max(abs(v)));
                if k == 249, qh = q; vh = v; end
            end
            tc.verifyEqual(qh, r.q, 'AbsTol', 2e-3);
            tc.verifyEqual(vh, r.qd, 'AbsTol', 0.05);
            tc.verifyEqual(q, A.swing.q_ready, 'AbsTol', 1e-2);   % back to ready
            tc.verifyLessThan(vm, pi);
        end

        function filterFollowsTheBounce(tc)
            % predicted through the table bounce the ball stays within 1 cm of the plant's
            P = perceptionParams(); G = tc.table();
            x = [G.x0 + 1.0; G.y0; G.z + 0.35; -3.5; 0.1; -1.5; 1]; x0 = x(1:6); nb = 0;
            for k = 1:150
                [x, ev] = plantBall(x, 0.002, tc.noPad(), P.ball, 0, G); nb = nb + (ev == 3);
            end
            tc.assertEqual(nb, 1);
            xp = ballPredict(x0, zeros(6), 0.3, 0, ballEkfInit().pad, P);
            tc.verifyEqual(xp(1:3), x(1:3), 'AbsTol', 0.01);
            tc.verifyEqual(xp(4:6), x(4:6), 'AbsTol', 0.05);
            % an estimate 1 cm inside the table still bounces, and the table's height error is in the covariance
            [xp, Pp] = ballPredict([G.x0 + 1; G.y0; G.z + P.ball.r - 0.01; -3.5; 0; -2], 1e-6 * eye(6), 0.1, 0, ballEkfInit().pad, P);
            tc.verifyGreaterThan(xp(6), 0.5); tc.verifyGreaterThan(sqrt(Pp(6, 6)), 0.05);
        end

        function unreachableChoiceIsReplaced(tc)
            % a hit committed from a wrong early estimate must not be kept (set R seed 3, ball 5)
            P = planningParams(); p0 = defaultParams(); G = P.table;
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0], 'q', [zeros(12, 1); P.ret.q_ready], 'qd', zeros(18, 1));
            b = struct('tracking', true, 'p', [G.x0; G.y0; G.z] + p0.launcher.p(:), 'v', launchBall(5.8, [-0.05; -0.05]), 'P_diag', zeros(6, 1));
            [b.p, b.v] = ballFlight(b.p, b.v, 0.15, P.ball.kd); k = 15;
            [~, s0] = returnPlan(returnPlanInit(), k * 0.01, b, est, 0, P.ret, P.ball, G);
            tc.assertTrue(s0.on);
            s = s0; s.xh = 0.30; s.t_hit = k * 0.01 + 0.5;      % too close to the body and too low
            [ee, s] = returnPlan(s, k * 0.01, b, est, 0, P.ret, P.ball, G);
            tc.assertLessThan(s0.t_hit, 0.72); tc.verifyEqual(s.xh, s0.xh, 'AbsTol', 1e-9);
            tc.verifyEqual(s.t_hit, s0.t_hit, 'AbsTol', 1e-9);
            tc.verifyTrue(ee.valid);
            % estimate a little inside the table at the bounce: still a plan
            b.p = [G.x0 + 0.9; G.y0; G.z + 0.01]; b.v = [-4.5; 0; -2.5];
            [~, s] = returnPlan(returnPlanInit(), 0.25, b, est, 0, P.ret, P.ball, G);
            tc.verifyTrue(s.on);
        end

        function ballsOutOfReachAreLetGo(tc)
            % no lean and no swing for a ball the standing robot cannot reach (EKF, side, seed 2, ball 8)
            P = planningParams(); K = P.ret; p0 = defaultParams(); G = P.table; pr = [0; 0; 0.546];
            b = struct('tracking', true, 'p', [2.5; 0; 1], 'v', [-4; 0; 0], 'P_diag', zeros(6, 1));
            for y = [0.54 K.reach_y(2) + 0.03, K.reach_y(2) + K.lean_max + K.lean_far + 0.02, 1.06]
                b.p(2) = y; l = returnLean(0, b, pr, K);
                tc.verifyEqual(l, 0.03 * (abs(y - K.reach_y(2) - 0.03) < 1e-9), 'AbsTol', 1e-9);
            end
            est = struct('p_WB', pr, 'q_WB', [1; 0; 0; 0], 'q', [zeros(12, 1); K.q_ready], 'qd', zeros(18, 1));
            b.p = [G.x0; G.y0; G.z] + p0.launcher.p(:); b.v = launchBall(5.3, [0; 0]);
            [~, s] = returnPlan(returnPlanInit(), 0, b, est, 0, K, P.ball, G);
            tc.assertTrue(s.on);
            t = s.t_hit - 0.3; [b.p, b.v] = ballFlight(b.p, b.v, 0.1, P.ball.kd);
            b.p(2) = b.p(2) + 0.6;                              % committed, then it turns out to pass far outside
            [ee, s] = returnPlan(s, t, b, est, 0, K, P.ball, G);
            tc.verifyFalse(s.on); tc.verifyEqual(ee.t_hit, 0);
        end

        function offlineRallyReturns(tc)
            r = offlineRally(5, 1);
            tc.verifyGreaterThanOrEqual(nnz(r.returned), 4);
            tc.verifyTrue(r.pass.fun05);
        end
    end
end
