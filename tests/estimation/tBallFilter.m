classdef tBallFilter < matlab.unittest.TestCase
    % Unit tests of the ball filter's paddle impact (ballPredict,
    % ballPredictUT, ballEkf): the predicted hit against the plant's ball
    % model, the propagated covariance through a hit against Monte Carlo,
    % and the filter tracking across a hit without a restart.

    properties
        P
        pad      % blade buffer: level blade at z 1.0 moving up at 0.5 m/s
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = perceptionParams();
            b = [0; 0.6; 0; 1.0; 0; 0; 1; 0; 0; 0.5; 0; 0; 0; 1];
            tc.pad = zeros(14, 12);
            for i = 1:12
                tc.pad(:, i) = b;
                tc.pad(1, i) = 0.01 * i;
                tc.pad(4, i) = 1.0 + 0.5 * (0.01 * i - 0.12);   % c_z(t) = 1 + 0.5 (t - 0.12)
            end
        end
    end

    methods (Test)
        function hitMatchesPlantModel(tc)
            B = tc.P.ball;
            x0 = [0.61; 0.01; 1.30; 0.1; 0; -1.5];
            % plant: 2 ms steps against the moving blade
            x = [x0; 1]; t = 0.0; ev = 0;
            while t < 0.25 - 1e-9
                c = [0.6; 0; 1.0 + 0.5 * (t - 0.12)];
                pd = struct('c', c, 'n', [0; 0; 1], 'v', [0; 0; 0.5], 'w', zeros(3, 1), 'radius', tc.P.paddle.radius);
                [x, e] = plantBall(x, 0.002, pd, B, -10);
                ev = max(ev, e); t = t + 0.002;
            end
            tc.assertEqual(ev, 1, 'the plant ball must hit');
            [xp, ~, hit] = ballPredict(x0, zeros(6), 0.25, 0, tc.pad, tc.P);
            tc.verifyEqual(hit, 1);
            % the plant takes the end-of-step velocity into the impact (2 ms steps):
            % up to g dt (1 + e) = 0.04 m/s from the exact crossing used here
            tc.verifyEqual(xp(4:6), x(4:6), 'AbsTol', 0.05);
            tc.verifyEqual(xp(1:3), x(1:3), 'AbsTol', 0.005);
        end

        function covarianceThroughHitMatchesMonteCarlo(tc)
            Pp = tc.P;
            Pp.ball_ekf.q_acc = 0; Pp.ball_ekf.sig_e = 0; Pp.ball_ekf.sig_et = 0;
            Pp.ball_ekf.sig_tilt = 0; Pp.ball_ekf.sig_vpad = 0; Pp.ball_ekf.sig_ppad = 0;
            x0 = [0.61; 0.01; 1.30; 0.1; 0; -1.5];
            P0 = diag([0.003 0.003 0.003 0.05 0.05 0.05].^2);
            [~, Pe] = ballPredict(x0, P0, 0.25, 0, tc.pad, Pp);
            [~, Pu] = ballPredictUT(x0, P0, 0.25, 0, tc.pad, Pp);
            rng(3);
            N = 3000; Y = zeros(6, N);
            L = chol(P0, 'lower');
            for i = 1:N
                Y(:, i) = ballPredict(x0 + L * randn(6, 1), zeros(6), 0.25, 0, tc.pad, Pp);
            end
            Pmc = cov(Y');
            sd = sqrt(diag(Pmc));
            tc.verifyEqual(sqrt(diag(Pe)), sd, 'RelTol', 0.15, 'EKF');
            tc.verifyEqual(sqrt(diag(Pu)), sd, 'RelTol', 0.15, 'UKF');
        end

        function tracksAcrossAHitWithoutRestart(tc)
            P = tc.P;
            est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], ...
                Simulink.data.dictionary.open('interfaces.sldd'));
            est.p_WB = [0; 0; 0.546]; est.q_WB = [1; 0; 0; 0];
            est.held_object = ObjectId.PADDLE;
            [pS, RS] = stereoPose(P.stereo);
            s = ballEkfInit();
            x = [0.61; 0.01; 1.45; 0.1; 0; 0.0; 1];
            hist = zeros(7, 0);                   % truth at each step (detections are 40 ms late)
            rng(4); restarts = 0; hits = 0; ev = 0;
            for k = 0:60
                t = k * 0.01;
                cz = 1.0 + 0.5 * (t - 0.12);
                est.p_tcp = [0.6; 0; cz] - P.paddle.offset(:);
                est.q_tcp = [1; 0; 0; 0]; est.twist_tcp = [0; 0; 0.5; 0; 0; 0];
                hist(:, end + 1) = [t; x(1:3); x(4:6)]; %#ok<AGROW>
                kd = max(1, size(hist, 2) - 4);
                pc = RS' * (hist(2:4, kd) - est.p_WB - pS) + 0.002 * randn(3, 1);
                det = struct('t', hist(1, kd), 'p_cam', pc, 'detected', true);
                [s, ball, d] = ballEkf(s, t, det, est, P);
                restarts = restarts + (d.event == 2); hits = hits + d.hit;
                for j = 1:5                       % plant, 2 ms steps
                    tj = t + 0.002 * (j - 1);
                    pd = struct('c', [0.6; 0; 1.0 + 0.5 * (tj - 0.12)], 'n', [0; 0; 1], 'v', [0; 0; 0.5], ...
                        'w', zeros(3, 1), 'radius', P.paddle.radius);
                    [x, e] = plantBall(x, 0.002, pd, P.ball, -10);
                    ev = max(ev, e);
                end
            end
            tc.assertEqual(ev, 1, 'the plant ball must hit');
            tc.verifyEqual(restarts, 0);
            tc.verifyEqual(hits, 1);
            tc.verifyEqual(double(ball.n_bounces), 1);
            % output at t = 0.60 against the truth at 0.60 (before the last plant steps)
            tc.verifyEqual(ball.v, hist(5:7, end), 'AbsTol', 0.1);
            tc.verifyEqual(ball.p, hist(2:4, end), 'AbsTol', 0.01);
        end
    end
end
