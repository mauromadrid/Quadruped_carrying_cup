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
            G = defaultParams().table; G.on = true; G.z = G.h; G.frame = [0 0 0];
        end
        function pad = noPad()
            pad = struct('c', [0; 0; -5], 'n', [0; 0; 1], 'v', zeros(3, 1), 'w', zeros(3, 1), 'radius', 0);
        end
    end

    methods (Test)
        function tableHeightFollowsTheGroundUnderTheFeet(tc)
            G = defaultParams().table; est.p_feet = [zeros(2, 4); 0.032 + 0.038 + [1 -1 1 -1] * 1e-3];   % height estimate 38 mm too high
            tc.verifyEqual(tableHeight(G, est, 0.032), G.h + 0.038, 'AbsTol', 1e-12);
        end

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
                    x = [[G.x0; G.y0; G.z] + L.p(:); v; 1; 0; 0; 0]; n = 0; net = false;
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

        function strikeAllowsForTheSpin(tc)
            % with the ball's spin known the return still lands on the target; without it, not
            P = planningParams(); G = tc.table(); B = P.ball;
            p = [0.45; 0.55; 0.95]; v = [-2.6; 0.05; -0.6]; tgt = [G.x0 + 2.05; G.y0; G.z + B.r];
            for w = [0 100 0; 0 0 100; 30 80 -60]'
                miss = [0 0];
                for know = 0:1
                    r = strikeSolve(p, v, tgt, 0.8, deg2rad(-45), P.ret.q_ready, [0; 0; 0.546], eye(3), P.ret, B, P.ret.q_ready, zeros(6, 1), P.ret.T_sw, w * know);
                    pad = struct('c', p - B.r * r.n, 'n', r.n, 'v', r.n * r.vpn, 'w', zeros(3, 1), 'radius', 0.075);
                    x = [p - 1e-4 * v + 1e-6 * r.n; v; 1; w]; ev = 0; k = 0;
                    while ev ~= 3 && ev ~= 2 && k < 2000
                        [x, ev] = plantBall(x, 0.001, pad, B, 0, G); k = k + 1;
                        if ev == 1, pad.radius = 0; end
                    end
                    miss(know + 1) = norm(x(1:2) - tgt(1:2));
                end
                tc.verifyLessThan(miss(2), 0.05); tc.verifyGreaterThan(miss(1), 0.08);
            end
        end

        function spinFromThePath(tc)
            % the fit to all of the camera's points finds the spin after the bounce
            p = defaultParams(); P = perceptionParams(); G = tc.table(); P.table.frame = [0 0 0]; rng(5);
            est = stubData('RobotStateBus'); est.p_WB = [0; 0; 0.546]; est.q_WB = [1; 0; 0; 0]; est.q_tcp = [1; 0; 0; 0]; e = zeros(3, 0);
            for w = [0 0 0; 0 100 0; 0 -100 0; 0 0 100; 0 0 -100]'
                x = [[G.x0; G.y0; G.z] + p.launcher.p(:); launchBall(5, [0.1; 0], p); 1; w]; s = ballEkfInit(); D = zeros(5, 0);
                for k = 1:600
                    x = plantBall(x, 0.002, tc.noPad(), p.ball, 0, G); t = 1 + k * 0.002;
                    if x(1) < G.x0 - 0.6, break, end
                    if mod(k, 5) == 0
                        [pc, ok] = plantBallDetect(x(1:3), 1, est.p_WB, eye(3), p.sensors.stereo, randn(3, 1), rand); D(:, end + 1) = [t; pc; ok]; %#ok<AGROW>
                        j = find(D(1, :) <= t - p.sensors.stereo.ball_latency + 1e-9, 1, 'last');
                        if ~isempty(j), xk = x; [s, b] = ballEkf(s, t, struct('t', D(1, j), 'p_cam', D(2:4, j), 'detected', D(5, j) > 0), est, P); end
                    end
                end
                e(:, end + 1) = b.w - x(8:10); %#ok<AGROW>
            end
            tc.verifyLessThan(sqrt(mean(e.^2, 2)), [25; 30; 35]);
            tc.verifyLessThan(norm(b.p - xk(1:3)), 0.03);               % at the filter's last step
        end

        function fitThatDoesNotExplainThePointsGivesWay(tc)
            % points that are no flight of a ball: spinFit answers with the network's spin
            P = perceptionParams(); G = tc.table(); G.frame = [0 0 0]; rng(7);
            s = ballEkfInit(); s = s.fit; wn = [1 2; 30 -60; 5 6];
            for k = 1:40
                z = [G.x0 + 2.2 - 0.04 * k + 0.15 * sin(k); G.y0 + 0.2 * cos(2 * k); G.z + 0.4];
                [w, s] = spinFit(s, 1 + 0.01 * k, z, 0.01, wn, k == 1, G, P.ball, P.ball_ekf.fit);
            end
            tc.verifyFalse(s.ok);
            tc.verifyEqual(w, wn);
        end

        function nextBallStartsItsOwnSpin(tc)
            % a new ball starts beside a returned one: the points of the old one are forgotten
            p = defaultParams(); P = perceptionParams(); G = tc.table(); P.table.frame = [0 0 0]; rng(6);
            est = stubData('RobotStateBus'); est.p_WB = [0; 0; 0.546]; est.q_WB = [1; 0; 0; 0]; est.q_tcp = [1; 0; 0; 0];
            nozzle = [G.x0; G.y0; G.z] + p.launcher.p(:); v = launchBall(6, [0; 0], p);
            s = ballEkfInit();
            for k = 1:45
                if k <= 30, x = nozzle + [-0.1; 0; -0.2] + (k - 30) * 0.01 * [4; 0; 0.3]; else, x = nozzle + (k - 31) * 0.01 * v; end
                [pc, ok] = plantBallDetect(x, 1, est.p_WB, eye(3), p.sensors.stereo, zeros(3, 1), 1);
                s = ballEkf(s, 1 + k * 0.01, struct('t', 1 + k * 0.01, 'p_cam', pc, 'detected', ok), est, P);
                if k == 30, n = s.spin.n; end
            end
            tc.verifyGreaterThan(n, 20);
            tc.verifyLessThanOrEqual(s.spin.n, 15);
        end

        function spinningBallsAreLaunchedOntoTheTable(tc)
            % the launcher allows for the curve: strong spin, one bounce on the near half, near the aim
            p = defaultParams(); G = tc.table(); B = p.ball; rng(7);
            for i = 1:12
                w = [50; 150; 150] .* (2 * rand(3, 1) - 1); aim = [0.45 * (2 * rand - 1); 0]; side = rand - 0.5;
                [v, ok] = launchBall(4 + 4 * rand, aim, p, side, w);
                x = [[G.x0; G.y0; G.z] + p.launcher.p(:) + [0; side; 0]; v; 1; w]; nb = 0;
                while x(1) > G.x0 + p.launcher.aim_x && x(3) > 0.1
                    [x, ev] = plantBall(x, 0.002, tc.noPad(), B, 0, G);
                    tc.assertNotEqual(ev, 4); nb = nb + (ev == 3);
                end
                tc.verifyTrue(ok); tc.verifyEqual(nb, 1);
                tc.verifyEqual(x(2), G.y0 + p.launcher.aim_yz(1) + aim(1), 'AbsTol', 0.06);
            end
        end

        function measuredRubber(tc)
            % the network matches measured hits it was not trained on, and the planner aims with it
            B = defaultParams().ball; P = planningParams(); G = tc.table(); f = load('paddleNetWeights.mat'); n = size(f.Xt, 1); e = zeros(n, 3);
            tc.assertEqual(B.net_on, 1);
            for i = 1:n
                v = [f.Xt(i, 1); 0; f.Xt(i, 2)]; w = 75 * [0; f.Xt(i, 4); 0];
                [v1, w1] = paddleBounce(v, w, [0; 0; 1], zeros(3, 1), B);
                e(i, :) = [v1(1) - v(1) - f.Yt(i, 1), v1(3) - v(3) - f.Yt(i, 2), w1(2) - w(2) - 75 * f.Yt(i, 4)];
            end
            tc.verifyLessThan(rms(vecnorm(e(:, 1:2), 2, 2)), 0.25);     % m/s
            tc.verifyLessThan(rms(e(:, 3)), 10);                        % rad/s
            rng(8); tgt = [G.x0 + 2.05; G.y0; G.z + 0.02];
            for i = 1:20
                c = [0.6; 0.2 + 0.5 * rand; 0.9 + 0.2 * rand]; v = [-2 - 2.5 * rand; rand - 0.5; -1.5 + 2 * rand]; w = [30; 150; 100] .* (2 * rand(3, 1) - 1);
                r = strikeSolve(c, v, tgt, 0.6, deg2rad(-45), P.ret.q_ready, [0; 0; 0.546], eye(3), P.ret, B, P.ret.q_ready, zeros(6, 1), 0.5, w);
                [v1, w1] = paddleBounce(v, w, r.n, r.vpn * r.n, B);
                tc.verifyLessThan(norm(ballFlightSpin(c, v1, w1, 0.6, B) - tgt), 0.02);
            end
        end

        function swingArrivesWithTheSpeed(tc)
            A = armTaskParams(); P = planningParams(); G = tc.table();
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0], 'v_WB', zeros(3, 1));
            r = strikeSolve([0.45; 0.55; 0.95], [-2.5; 0.05; -0.6], [3.10; G.y0; G.z + 0.02], 0.8, deg2rad(-45), P.ret.q_ready, est.p_WB, eye(3), P.ret, P.ball);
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

        function bodyShiftFollowsTheBallSpeed(tc)
            % toward the table for slow balls, away from it for fast ones, kept until the ball is gone
            P = planningParams(); K = P.ret; G = P.table; G.frame = [0 0 0];
            b = struct('tracking', true, 'p', [G.x0 + 1.8; G.y0; G.z + 0.4], 'v', [-4.5; 0; 0], 'P_diag', zeros(6, 1));
            s0 = struct('goal', 0, 'on', false); v = [4.5 5.5 6.5]; want = [K.fore_max 0 -K.back_max];
            for k = 1:3
                b.v(1) = -v(k); s = returnFore(s0, b, [0; 0], K, G);
                tc.verifyEqual(s.goal, want(k), 'AbsTol', 1e-9);
                b.v(1) = -5; s = returnFore(s, b, [0; 0], K, G);
                tc.verifyEqual(s.goal, want(k), 'AbsTol', 1e-9);
            end
            b.tracking = false; s = returnFore(s, b, [0; 0], K, G);
            tc.verifyEqual(s.goal, 0);
        end

        function coriolisMatchesTheRobotModel(tc)
            % armCoriolis against the full robot's velocity product (rigidBodyTree)
            rb = b2z1Tree('floating'); [~, idx] = b2z1JointMap(rb); v = idx(13:18) - 1; rng(1);
            for k = 1:5
                q = homeConfiguration(rb); q(1:7) = [1 0 0 0 0 0 0]';
                qa = [0.5; 1.5; -1.2; 0.3; 0.3; 0.3] + 0.5 * randn(6, 1); w = 2 * randn(6, 1);
                q(idx(13:18)) = qa; qd = zeros(size(massMatrix(rb, q), 1), 1); qd(v) = w;
                c = velocityProduct(rb, q, qd); c = c(v);
                tc.verifyEqual(armCoriolis(qa, w, 0, zeros(3, 1)), c(:), 'AbsTol', 2e-3);
            end
        end

        function filterFollowsTheBounce(tc)
            % predicted through the table bounce the ball stays within 1 cm of the plant's
            P = perceptionParams(); G = tc.table(); P.table.frame = [0 0 0];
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
            P = planningParams(); p0 = defaultParams(); G = P.table; G.frame = [0 0 0];
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0], 'q', [zeros(12, 1); P.ret.q_ready], 'qd', zeros(18, 1));
            b = struct('tracking', true, 'p', [G.x0; G.y0; G.z] + p0.launcher.p(:), 'v', launchBall(5.8, [-0.05; -0.05]), 'w', zeros(3, 1), 'P_diag', zeros(6, 1));
            [b.p, b.v] = ballFlight(b.p, b.v, 0.15, P.ball.kd); k = 15;
            [~, s0] = returnPlan(returnPlanInit(), k * 0.01, b, est, 0, P.ret, P.ball, G);
            tc.assertTrue(s0.on);
            s = s0; s.xh = 0.30; s.t_hit = k * 0.01 + 0.5;      % too close to the body and too low
            [ee, s] = returnPlan(s, k * 0.01, b, est, 0, P.ret, P.ball, G);
            tc.verifyTrue(s.on); tc.verifyGreaterThan(s.xh, 0.40);      % another hit, one the arm can make
            tc.verifyTrue(s.r.ok); tc.verifyLessThan(s.r.cost, P.ret.c_max);
            tc.verifyEqual(s.t_hit, s0.t_hit, 'AbsTol', 0.1);
            tc.verifyTrue(ee.valid);
            % estimate a little inside the table at the bounce: still a plan
            b.p = [G.x0 + 0.9; G.y0; G.z + 0.01]; b.v = [-4.5; 0; -3.0];
            [~, s] = returnPlan(returnPlanInit(), 0.25, b, est, 0, P.ret, P.ball, G);
            tc.verifyTrue(s.on);
        end

        function ballsOutOfReachAreLetGo(tc)
            % no lean and no swing for a ball the standing robot cannot reach (EKF, side, seed 2, ball 8)
            P = planningParams(); K = P.ret; p0 = defaultParams(); G = P.table; G.frame = [0 0 0]; pr = [0; 0; 0.546];
            b = struct('tracking', true, 'p', [2.5; 0; 1], 'v', [-4; 0; 0], 'w', zeros(3, 1), 'P_diag', zeros(6, 1));
            for y = [0.54 K.reach_y(1, 2) + 0.03, K.reach_y(1, 2) + K.lean_max + K.lean_far + 0.02, 1.15]
                b.p(2) = y; l = returnLean(0, b, pr, K, G);
                tc.verifyEqual(l, 0.03 * (abs(y - K.reach_y(1, 2) - 0.03) < 1e-9), 'AbsTol', 1e-9);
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

        function returnsLandAtTheAimPoint(tc)
            % ball state known: the returns land where aim_point says; a point off the table is moved onto it
            L = defaultParams().table;
            r = offlineRally(2, 1, 'Ideal', true, 'Zone', 3, 'Aim', [1.8 0.4]);
            tc.verifyEqual(r.land, repmat([1.8 0.4], 2, 1), 'AbsTol', 0.12);
            r = offlineRally(2, 1, 'Ideal', true, 'Zone', 3, 'Aim', [9 -9]);
            tc.verifyEqual(r.land, repmat([L.len - 0.1, 0.1 - L.width / 2], 2, 1), 'AbsTol', 0.12);
        end

        function turnedTableChangesNothing(tc)
            % table and robot moved and turned together: the same landing points
            a = offlineRally(2, 1);
            b = offlineRally(2, 1, 'Frame', [-0.4 1 pi]);
            tc.verifyEqual(b.land, a.land, 'AbsTol', 1e-6);
            % other angles: planning starts on the ball's variance per world axis, so a little earlier or later
            b = offlineRally(2, 1, 'Frame', [1 -2 -2.2]);
            tc.verifyEqual(b.land, a.land, 'AbsTol', 0.03);
        end
    end
end
