classdef tHeldCup < matlab.unittest.TestCase
    % heldCup (CUP-08): the cup in the hand, from the arm joint torques.
    methods (Test)
        function tellsTheCupFromAnEmptyHand(tc)
            E = estimationParams(); est = E.tpl.est; est.valid = true;
            est.q_WB = [cosd(4); 0; sind(4); 0];                        % body pitched 8 deg
            gB = quat2rotm(est.q_WB')' * [0; 0; -E.g];
            s = stubData('SensorBus'); s.q(13:18) = [-0.06; 1.63; -1.15; -0.5; 0; 0];
            for m = [0 0.42 0.58]                                       % empty, lightest and heaviest cup of set R
                h = struct('m', 0, 'on', false); s.gripper_q = 0;
                for k = 1:1500
                    n = 0.5 * sin(2 * pi * 2 * k * E.dt) * ones(6, 1);   % N m, the body sways
                    s.tau_meas(13:18) = armGravity(s.q(13:18), gB, m, E.held.com) + n;
                    [h, e] = heldCup(h, s, est, E);
                end
                tc.verifyEqual(h.m, m, 'AbsTol', 0.05);
                tc.verifyEqual(e.held_object == ObjectId.CUP, m > 0);
            end
            s.tau_meas(13:18) = armGravity(s.q(13:18), gB, 0, E.held.com);     % the cup is lost
            for k = 1:1000, [h, e] = heldCup(h, s, est, E); end
            tc.verifyEqual(e.held_object, ObjectId.NONE);
        end

        function anOpenGripperHoldsNothing(tc)
            E = estimationParams(); est = E.tpl.est; est.valid = true; est.q_WB = [1; 0; 0; 0];
            s = stubData('SensorBus'); s.q(13:18) = [-0.06; 1.63; -1.15; -0.5; 0; 0]; s.gripper_q = 0.8;
            s.tau_meas(13:18) = armGravity(s.q(13:18), [0; 0; -E.g], 0.5, E.held.com);
            h = struct('m', 0.5, 'on', true);
            [h, e] = heldCup(h, s, est, E);
            tc.verifyFalse(h.on); tc.verifyEqual(e.held_object, ObjectId.NONE);
        end
    end
end
