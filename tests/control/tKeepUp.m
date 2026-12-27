classdef tKeepUp < matlab.unittest.TestCase
    % Unit tests of the fun-task L1 pieces: arm kinematics and gravity, ball
    % model, ball EKF, keep-up planner, paddle reference.

    methods (Test)
        function armFkMatchesUrdf(tc)
            rb = b2z1Tree('fixed');
            [~, idx] = b2z1JointMap(rb);
            rng(1);
            for k = 1:5
                qa = (rand(6, 1) - 0.5) * 2;
                qc = homeConfiguration(rb); qc(idx(13:18)) = qa;
                T = getTransform(rb, qc, 'gripperStator');
                pt = T * [0.13; 0; 0; 1];
                [p, R, J] = armFk(qa);
                tc.verifyEqual(p, pt(1:3), 'AbsTol', 1e-9);
                tc.verifyEqual(R, T(1:3, 1:3), 'AbsTol', 1e-9);
                h = 1e-6; Jn = zeros(3, 6);
                for j = 1:6
                    dq = qa; dq(j) = dq(j) + h;
                    Jn(:, j) = (armFk(dq) - p) / h;
                end
                tc.verifyEqual(J(1:3, :), Jn, 'AbsTol', 1e-5);
            end
        end

        function armGravityMatchesUrdf(tc)
            rb = b2z1Tree('fixed'); rb.DataFormat = 'column'; rb.Gravity = [0 0 -9.81];
            [~, idx] = b2z1JointMap(rb);
            qa = [0.2; 1.4; -0.9; -0.6; 0.3; 0.1];
            qc = zeros(numel(homeConfiguration(rb)), 1); qc(idx(13:18)) = qa;
            tg = gravityTorque(rb, qc);
            tc.verifyEqual(armGravity(qa, [0; 0; -9.81], 0, zeros(3, 1)), tg(idx(13:18)), 'AbsTol', 1e-3);   % URDF values rounded to 4 digits
        end

        function ikReachesHomeFromRest(tc)
            % from the folded rest posture the IK path ends elbow-up, inside the limits
            A = armTaskParams();
            q = zeros(6, 1);
            for k = 1:200
                u = min(k / 150, 1);
                pD = (1 - u) * [0.218; 0; 0.2485] + u * A.tcp_home(:);
                q = armIkStep(q, pD, eye(3), zeros(3, 1), zeros(3, 1), A.tcp, 2);
                q = min(max(q, A.q_min), A.q_max);
            end
            p = armFk(q, A.tcp);
            tc.verifyEqual(p, A.tcp_home(:), 'AbsTol', 1e-4);
            tc.verifyGreaterThan(q(2), 0.5);
        end

        function plannedBladeSendsBallToTarget(tc)
            % the planned blade normal and speed give the planned outgoing velocity
            p0 = defaultParams(); B = p0.ball;
            K = planningParams().keepup;
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0]);
            cHome = est.p_WB + K.tcp_home(:) + K.offset(:);
            ball = struct('tracking', true, 'p', cHome + [0.03; -0.02; 0.3], 'v', [0.1; 0.05; -0.5]);
            [ee, info] = keepUpPlan(1.0, ball, est, K, B);
            tc.verifyEqual(ee.task, EeTask.STRIKE);
            tc.verifyGreaterThan(ee.t_hit, 1.0);
            % impact law with the planned blade
            n = info.n; vb = ee.twist(1:3);
            vr = info.v_in - vb; vn = n' * vr;
            vo = vb + B.e_t * (vr - vn * n) - B.e * vn * n;
            tc.verifyEqual(vo(3), info.v_out(3), 'AbsTol', 0.05);
            tc.verifyLessThan(norm(vo(1:2) - info.v_out(1:2)), 0.1);
            % the ball comes back toward the home centre
            tc.verifyLessThan(sign(vo(1)) * sign(cHome(1) - info.p_hit(1)), 1 + eps);
        end

        function noTrackHoldsHome(tc)
            K = planningParams().keepup; p0 = defaultParams();
            est = struct('p_WB', [1; 2; 0.546], 'q_WB', [cos(0.3); 0; 0; sin(0.3)]);
            ee = keepUpPlan(1.0, struct('tracking', false, 'p', zeros(3, 1), 'v', zeros(3, 1)), est, K, p0.ball);
            tc.verifyEqual(ee.t_hit, 0);
            R = [cos(0.6) -sin(0.6) 0; sin(0.6) cos(0.6) 0; 0 0 1];
            tc.verifyEqual(ee.p, est.p_WB + R * K.tcp_home(:), 'AbsTol', 1e-9);
        end

        function ekfTracksFallingBall(tc)
            P = perceptionParams();
            s = ballEkfInit();
            est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], ...
                Simulink.data.dictionary.open('interfaces.sldd'));
            est.p_WB = [0; 0; 0.546]; est.q_WB = [1; 0; 0; 0];   % no paddle held
            x = [0.67; 0; 1.4; 0.1; 0; 0; 1];
            rng(2);
            [pS, RS] = stereoPose(P.stereo);
            for k = 0:40
                t = k * 0.01;
                pc = RS' * (x(1:3) - est.p_WB - pS) + 0.002 * randn(3, 1);
                det = struct('t', t, 'p_cam', pc, 'detected', true);
                [s, ball] = ballEkf(s, t, det, est, P);
                [x(1:3), x(4:6)] = ballFlight(x(1:3), x(4:6), 0.01, P.ball.kd);
            end
            [pT, vT] = ballFlight(x(1:3), x(4:6), -0.01, P.ball.kd);   % truth at t
            tc.verifyTrue(ball.tracking);
            tc.verifyLessThan(norm(ball.p - pT), 0.005);
            tc.verifyLessThan(norm(ball.v - vT), 0.1);
        end

        function paddleRefMeetsTheHit(tc)
            % the reference reaches the planned centre with the planned velocity
            A = armTaskParams();
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0]);
            s = armTaskInit(); s = s.ref;
            cH = est.p_WB + A.tcp_home(:) + A.offset(:);
            s.c = cH; s.init = true; s.t_ret = 0;
            ee = struct('p', cH - A.offset(:) + [0.02; 0; -0.01], 'q', [1; 0; 0; 0], ...
                'twist', [0; 0; 0.3; 0; 0; 0], 't_hit', 0.4);
            for k = 0:199
                t = k * 0.002;
                [s, c, v] = paddleRef(s, t, 0.002, ee, est, A);
                if abs(t + 0.002 - 0.4) < 1e-9, cHit = c; vHit = v; end
            end
            tc.verifyEqual(cHit, cH + [0.02; 0; -0.01], 'AbsTol', 1e-3);
            tc.verifyEqual(vHit, [0; 0; 0.3], 'AbsTol', 0.02);
        end

        function latePlanIsIgnored(tc)
            % a hit first planned 10 ms ahead is not chased
            A = armTaskParams();
            est = struct('p_WB', [0; 0; 0.546], 'q_WB', [1; 0; 0; 0]);
            s = armTaskInit(); s = s.ref;
            cH = est.p_WB + A.tcp_home(:) + A.offset(:);
            s.c = cH; s.init = true; s.t_ret = 0;
            ee = struct('p', cH - A.offset(:) + [0.05; 0; 0], 'q', [1; 0; 0; 0], ...
                'twist', [0; 0; 0.3; 0; 0; 0], 't_hit', 0.01);
            [s, c, v, a] = paddleRef(s, 0, 0.002, ee, est, A);
            tc.verifyEqual(c, cH, 'AbsTol', 1e-6);
            tc.verifyLessThan(norm(a), 1);
        end

        function ballBouncesOffMovingBlade(tc)
            B = defaultParams().ball;
            pad = struct('c', [0; 0; 1], 'n', [0; 0; 1], 'v', [0; 0; 0.5], 'w', zeros(3, 1), 'radius', 0.075);
            x = [0; 0; 1 + B.r + 0.001; 0; 0; -2; 1];
            [x, ev] = plantBall(x, 0.002, pad, B, 0);
            tc.verifyEqual(ev, 1);
            tc.verifyEqual(x(6), 0.5 + B.e * 2.5, 'AbsTol', 0.05);
            % outside the disc: no hit
            x = [0.1; 0; 1 + B.r + 0.001; 0; 0; -2; 1];
            [~, ev] = plantBall(x, 0.002, pad, B, 0);
            tc.verifyEqual(ev, 0);
        end
    end
end
