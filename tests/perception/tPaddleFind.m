classdef tPaddleFind < matlab.unittest.TestCase
    % paddleFind: the paddle on its stand, seen by the wrist depth camera, with the
    % robot's own position wrong by as much as after the stairs.
    properties
        enums                       % keeps the dictionary's enums loaded (ObjectId)
    end
    methods (TestClassSetup)
        function loadEnums(tc)
            tc.enums = {stubData('RobotStateBus'), missionParams()};
        end
    end
    methods (Test)
        function theHandMeetsTheHandleDespiteTheDrift(tc)
            r = RandStream('mt19937ar', 'Seed', 1); E = zeros(1, 30); F = E; A = E;
            for i = 1:30
                err = [0.03 * (2 * rand(r, 2, 1) - 1); deg2rad(2.5) * (2 * rand(r) - 1)];
                [P, Pp, est, gg, hand] = tPaddleFind.scene(err);
                s = paddleFindInit(); o = tPaddleFind.noObjects();
                for k = 1:10, [o, s] = paddleFind(s, plantWristDepth(gg, false, P, randn(r, 120, 160)), est, o, Pp.pad); end
                tc.verifyTrue(o.seen(2)); tc.verifyFalse(o.seen(1), 'the cup''s slot is left alone');
                h = P.pad_stand(1:3)';
                E(i) = norm(hand(o.p(:, 2)) - h); F(i) = norm(hand(h) - h);
                A(i) = abs(2 * atan2(o.q(4, 2), o.q(1, 2)) - P.pad_stand(4) - err(3));
            end
            tc.verifyLessThan(max(E), 0.006, 'the grasp allows 30 mm');
            tc.verifyGreaterThan(max(F), 0.03, 'without the camera some of these miss');
            tc.verifyLessThan(rad2deg(max(mod(A + pi, 2 * pi) - pi)), 4, 'direction of the handle');
        end

        function aTakenPaddleIsForgotten(tc)
            [P, Pp, est, gg] = tPaddleFind.scene([0; 0; 0]); s = paddleFindInit(); o = tPaddleFind.noObjects(); z = zeros(120, 160);
            for k = 1:10, [o, s] = paddleFind(s, plantWristDepth(gg, false, P, z, false), est, o, Pp.pad); end
            for k = 1:9, [o, s] = paddleFind(s, plantWristDepth(gg, false, P, z, true), est, o, Pp.pad); end
            tc.verifyTrue(o.seen(2), 'not after a few bad frames');
            [o, s] = paddleFind(s, plantWristDepth(gg, false, P, z, true), est, o, Pp.pad);
            tc.verifyFalse(o.seen(2), 'the stand alone is not a paddle');
            for k = 1:5, [o, s] = paddleFind(s, plantWristDepth(gg, false, P, z, false), est, o, Pp.pad); end
            tc.verifyTrue(o.seen(2));
        end

        function notFromAMovingHandOrHalfAPaddle(tc)
            [P, Pp, est, gg] = tPaddleFind.scene([0; 0; 0]); z = zeros(120, 160); o = tPaddleFind.noObjects();
            e2 = est; e2.twist_tcp(1) = 0.3; wd = plantWristDepth(gg, false, P, z);
            e3 = est; e3.twist_tcp(5) = 0.5; c = {est, 8, 'still'; e2, 0, 'hand moving'; e3, 0, 'hand turning'};
            for i = 1:3
                s = paddleFindInit();
                for k = 1:10, [~, s] = paddleFind(s, wd, c{i, 1}, o, Pp.pad); end
                tc.verifyEqual(s.n, c{i, 2}, c{i, 3});
            end
            R = quat2rotm(gg.state.q_tcp'); y = P.pad_stand(4);                      % the picture ends at the middle of the blade
            b = R' * (P.pad_stand(1:3)' + P.paddle.offset(1) * [cos(y); sin(y); 0] - gg.state.p_tcp) - P.wrist.xyz(:);
            wd.depth(:, 1:round(80 - b(2) / b(1) * 80 / tan(P.wrist.hfov / 2))) = 0;
            s = paddleFindInit();
            for k = 1:10, [~, s] = paddleFind(s, wd, est, o, Pp.pad); end
            tc.verifyEqual(s.n, 0, 'half of it in the picture');
        end
    end
    methods (Static)
        function [P, Pp, est, gg, hand] = scene(err)
            % err: [x y yaw] of the robot's estimate. hand: real place of the hand for a place it believes in
            P = plantParams(); P.pick = true; Pp = perceptionParams(); K = planningParams();
            pB = [-0.12; 0; 0.55]; y = err(3);
            est = struct('p_WB', pB + [err(1:2); 0], 'q_WB', [cos(y / 2); 0; 0; sin(y / 2)], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], ...
                'gripper_q', 0.8, 'held_object', ObjectId.NONE, 'twist_tcp', zeros(6, 1));
            [~, g] = graspPlan(graspPlanInit(), 0, est, tPaddleFind.noObjects(), K.graspPad, K.tpl.ee);
            Rz = [cos(y) sin(y) 0; -sin(y) cos(y) 0; 0 0 1];
            hand = @(p) pB + Rz * (p - est.p_WB);
            est.p_tcp = g.p1; est.q_tcp = g.q1;
            gg.state.p_tcp = hand(g.p1); gg.state.q_tcp = rotm2quat(Rz * quat2rotm(g.q1'))';
        end
        function obj = noObjects()
            obj = struct('p', zeros(3, 3), 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', false(3, 1), 'confidence', zeros(3, 1));
        end
    end
end
