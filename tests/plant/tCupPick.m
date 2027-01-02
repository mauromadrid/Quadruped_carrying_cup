classdef tCupPick < matlab.unittest.TestCase
    % plantCupObject and plantCupWrench (CUP-08): the grasp latch and the cup's load.
    methods (Test)
        function latchesOnlyAtTheGripPointWithTheGripperClosed(tc)
            P = plantParams(); P.pick = true; P.ped = [0.55 -0.5 0.69 0];
            grip = [0.55; -0.5; 0.69 + P.cup.grip_height];
            g.state = struct('p_tcp', grip + [0.05; 0; 0], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0);
            lat = plantCupObject(false, g, P);
            tc.verifyFalse(lat, '5 cm off');
            g.state.p_tcp = grip; g.state.gripper_q = 0.8;
            tc.verifyFalse(plantCupObject(false, g, P), 'gripper open');
            g.state.q_tcp = [cos(0.3); sin(0.3); 0; 0];            % 34 deg tilted
            g.state.gripper_q = 0;
            tc.verifyFalse(plantCupObject(false, g, P), 'hand tilted');
            g.state.q_tcp = [1; 0; 0; 0];
            [lat, pc] = plantCupObject(false, g, P);
            tc.verifyTrue(lat);
            g.state.p_tcp = grip + [0; 0; 0.3];
            [lat, pc] = plantCupObject(lat, g, P);
            tc.verifyTrue(lat, 'stays latched');
            tc.verifyEqual(pc, g.state.p_tcp, 'moves with the hand');
        end

        function lettingGoStandsOrDropsTheCup(tc)
            P = plantParams(); P.pick = true; P.ped = [0.55 -0.5 0.69 0.2]; top = 0.69 + P.cup.grip_height;
            on = [0.56; -0.47; top + 0.004]; q0 = [1; 0; 0; 0]; tilt = [cos(0.06); sin(0.06); 0; 0];
            cases = {on, q0, 0, 'stands'; on + [0; 0; 0.02], q0, 1, 'too high'; on + [0; 0; -0.02], q0, 1, 'too deep'
                     on + [0.12; 0; 0], q0, 1, 'over the edge'; on, tilt, 1, 'tilted'};
            for i = 1:size(cases, 1)
                g.state = struct('p_tcp', cases{i, 1}, 'q_tcp', cases{i, 2}, 'gripper_q', 0.2);
                [lat, ~, ~, rest] = plantCupObject(true, g, P);
                tc.verifyTrue(lat, 'still closed');
                g.state.gripper_q = 0.35;
                [lat, pc, ~, rest] = plantCupObject(lat, g, P, rest);
                tc.verifyFalse(lat); tc.verifyEqual(rest(5), cases{i, 3}, cases{i, 4});
                if i == 1, tc.verifyEqual(pc, [on(1:2); top], 'AbsTol', 1e-12); end
                g.state.p_tcp = pc; g.state.q_tcp = q0; g.state.gripper_q = 0;
                tc.verifyEqual(plantCupObject(false, g, P, rest), cases{i, 3} == 0, 'a standing cup can be gripped again');
            end
        end

        function paddleLatchesOnItsStandOnly(tc)
            P = plantParams(); P.pick = true;
            h = P.pad_stand(1:3)'; y = P.pad_stand(4);
            g.state = struct('p_tcp', h + [0.02; 0; 0], 'q_tcp', [cos(y / 2); 0; 0; sin(y / 2)], 'gripper_q', 0.8);
            tc.verifyFalse(plantPaddleObject(false, g, P), 'gripper open');
            g.state.gripper_q = 0;
            tc.verifyTrue(plantPaddleObject(false, g, P));
            g.state.p_tcp = h + [0.04; 0; 0];
            tc.verifyFalse(plantPaddleObject(false, g, P), 'beside the handle');
            tc.verifyTrue(plantPaddleObject(true, g, P), 'stays in the hand');
            g.state.p_tcp = h; g.state.q_tcp = [cos(y / 2 + 0.2); 0; 0; sin(y / 2 + 0.2)];
            tc.verifyFalse(plantPaddleObject(false, g, P), 'hand across the handle');
            g.state.q_tcp = [cos(y / 2); 0; 0; sin(y / 2)];
            P.pad_slip = 1; lat = false; n = [0; 0]; got = zeros(1, 4);          % slips once: held at the second closing
            for k = 1:4
                g.state.gripper_q = 0.8 * mod(k, 2);
                for j = 1:5, [lat, n] = plantPaddleObject(lat, g, P, n); end
                got(k) = lat;
            end
            tc.verifyEqual(got, [0 0 0 1]);
            P.pick = false;
            tc.verifyFalse(plantPaddleObject(false, g, P), 'runs without a pick-up');
        end

        function launcherStartsWhenTheRobotStandsAtTheTable(tc)
            P = plantParams(); f = P.table.frame; y = f(3) - 2 * pi + 0.05;       % heading once more round: the same
            g.state = struct('held_object', ObjectId.PADDLE, 'p_WB', [f(1) + 0.03; f(2); 0.55], 'v_WB', zeros(3, 1), ...
                'q_WB', [cos(y / 2); 0; 0; sin(y / 2)]);
            [go, t0] = launcherReady(1e9, 0, 10, g, P); tc.verifyEqual(go, 10, 'standing there since 0 s');
            g.state.v_WB(1) = 0.2; [go, t0] = launcherReady(1e9, 0, 10, g, P);
            tc.verifyEqual([go t0], [1e9 10], 'still moving');
            g.state.v_WB(1) = 0; tc.verifyEqual(launcherReady(1e9, t0, 12, g, P), 1e9, 'not long enough');
            tc.verifyEqual(launcherReady(1e9, t0, 13.1, g, P), 13.1);
            tc.verifyEqual(launcherReady(13.1, t0, 20, g, P), 13.1, 'starts once');
            h = g; h.state.held_object = ObjectId.NONE; tc.verifyEqual(launcherReady(1e9, 0, 10, h, P), 1e9, 'no paddle');
            h = g; h.state.q_WB = [1; 0; 0; 0]; tc.verifyEqual(launcherReady(1e9, 0, 10, h, P), 1e9, 'back to the table');
        end

        function weightActsOnlyOnceLatched(tc)
            P = plantParams(); P.pick = true;
            cup = [1; 0; 0; 0; zeros(9, 1); 0; 0; 0];
            w = plantCupWrench(false, cup, zeros(3, 1), P);
            tc.verifyEqual(w, zeros(6, 1));
            w = plantCupWrench(true, cup, zeros(3, 1), P);
            tc.verifyEqual(w(1:3), [0; 0; -P.pick_mass * P.g], 'AbsTol', 1e-12);
            tc.verifyEqual(w(4:6), cross(P.cup.com(:), w(1:3)), 'AbsTol', 1e-12);
        end
    end
end