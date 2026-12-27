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