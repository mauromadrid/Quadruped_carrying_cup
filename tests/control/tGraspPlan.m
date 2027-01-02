classdef tGraspPlan < matlab.unittest.TestCase
    % graspPlan (CUP-08): look, pre-grasp, in, close, lift, carry position; hand upright at the cup.
    properties
        enums                       % keeps the dictionary's enums loaded (ObjectId)
    end
    methods (TestClassSetup)
        function loadEnums(tc)
            tc.enums = stubData('RobotStateBus');
        end
    end
    methods (Test)
        function goesThroughThePhasesToTheCup(tc)
            K = planningParams(); G = K.grasp;
            est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', ObjectId.CUP);
            cup = [0.55; -0.5; 0.72];
            obj = struct('p', [cup zeros(3, 2)], 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', [true; false; false], 'confidence', [1; 0; 0]);
            g = graspPlanInit(); ee = K.tpl.ee;
            t = 0; ph = []; pIn = [];
            while t < 20
                if g.phase == 3, est.gripper_q = 0; end         % the gripper closes in the close phase
                [ee, g] = graspPlan(g, t, est, obj, G, ee);
                ph(end + 1) = g.phase; %#ok<AGROW>
                if g.phase == 3 && isempty(pIn), pIn = ee.p; R = quat2rotm(ee.q'); end
                t = t + G.dt;
            end
            tc.verifyEqual(unique(ph), 0:6);
            tc.verifyTrue(all(diff(ph) >= 0), 'phases only advance');
            tc.verifyLessThan(norm(pIn - cup), 1e-9, 'hand at the grip point when closing');
            tc.verifyGreaterThan(R(3, 3), cos(deg2rad(1)), 'hand upright');
            tc.verifyEqual(ee.p, est.p_WB + G.home(:), 'AbsTol', 1e-9, 'at the carry position');
            tc.verifyEqual(ee.task, EeTask.GRASP);
        end

        function anEmptyHandTriesAgain(tc)
            % the torques show no cup after the lift: open, look and grip again, without a jump of
            % the hand; carried off only once the cup is held, never after the last try
            K = planningParams(); G = K.grasp; cup = [0.55; -0.5; 0.72];
            for good = [2 3 inf]                                    % the pick-up that holds the cup
                est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', ObjectId.NONE);
                obj = struct('p', [cup zeros(3, 2)], 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', [true; false; false], 'confidence', [1; 0; 0]);
                g = graspPlanInit(); ee = K.tpl.ee; p = []; ph = [];
                for t = 0:G.dt:50
                    [ee, g] = graspPlan(g, t, est, obj, G, ee);
                    p(:, end + 1) = ee.p; ph(end + 1) = g.phase; %#ok<AGROW>
                    est.gripper_q = 0.8 * (g.phase < 3);
                    est.held_object = ObjectId.NONE;
                    if g.phase >= 3 && g.tries + 1 >= good, est.held_object = ObjectId.CUP; end
                end
                tc.verifyEqual(sum(diff(ph) == 1 & ph(1:end-1) == 2), min(good, G.n_try), 'pick-ups');
                tc.verifyEqual(ph(end), 4 + 2 * isfinite(good));
                tc.verifyLessThan(max(vecnorm(diff(p, 1, 2))) / G.dt, 1, 'no jump of the hand');
            end
        end

        function thePaddleCountsWhateverItWeighs(tc)
            % graspPad: any load in the hand is the paddle (the cup stands on its pedestal); empty: try again
            K = planningParams(); G = K.graspPad; pad = G.prior + [0.02; -0.02; 0];
            for what = [ObjectId.NONE ObjectId.PADDLE ObjectId.CUP]
                est = struct('p_WB', [-0.12; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', what);
                obj = struct('p', [pad zeros(3, 2)], 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', [true; false; false], 'confidence', [1; 0; 0]);
                g = graspPlanInit(); ee = K.tpl.ee; n = 0; was = 0;
                for t = 0:G.dt:45
                    [ee, g] = graspPlan(g, t, est, obj, G, ee);
                    if g.phase == 3 && was ~= 3, n = n + 1; tc.verifyEqual(ee.p, pad, 'AbsTol', 1e-9, 'where the camera sees it'); end
                    was = g.phase; est.gripper_q = 0.8 * (g.phase < 3);
                end
                tc.verifyEqual([n g.phase], [1 + 2 * (what == ObjectId.NONE), 6 - 2 * (what == ObjectId.NONE)]);
            end
        end

        function armKeepsUpWithTheCupInTheHand(tc)
            % carrying the cup from the pedestal (phase 5), the joint command follows every
            % 50 Hz sample of the path at once and keeps its speed; with an empty hand (phase 0)
            % it sets off slowly
            P = controlWParams(); A = P.arm;
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
            est.p_WB = [0; 0; 0.55]; est.q_WB = [1; 0; 0; 0]; est.gripper_q = 0;
            q0 = [-0.6; 1.97; -0.82; -1.16; 0.08; 0]; est.q(13:18) = q0;
            [p0, R0] = armFk(q0, A.tcp);
            cmd = stubData('ActuatorCmdBus'); cup = stubData('CupStateBus'); fh = stubData('FootholdPlanBus');
            ee = stubData('EeRefBus'); ee.task = EeTask.GRASP; ee.q = rotm2quat(R0)';
            v = [0.04; 0.23; 0.12];
            for phase = [5 0]
                sa = armTaskInit(); ee.t_hit = phase; ee.twist = [v; zeros(3, 1)]; tau = zeros(2, 0); worst = 0; still = 0; rate = 0; last = q0;
                for k = 0:249
                    t = k * P.dt;
                    if mod(k, 10) == 0, ee.p = est.p_WB + p0 + v * t; end
                    [cmd, sa, info] = armTask(sa, t, cmd, est, ee, P, fh, cup);
                    if k == 0 && phase == 5, sa.qik = q0; sa.q = q0; end    % already on the path
                    if k > 50, worst = max(worst, norm(armFk(cmd.q_des(13:18), A.tcp) - (ee.p - est.p_WB))); still = still + ~any(cmd.qd_des(13:18)); end
                    if k < 25, rate = max(rate, max(abs(cmd.q_des(13:18) - last)) / P.dt); end
                    last = cmd.q_des(13:18); tau(:, end + 1) = cmd.tau_ff(14:15); %#ok<AGROW>
                end
                if phase == 5
                    tc.verifyLessThan(worst, 0.002, 'the command is on the path');
                    tc.verifyEqual(still, 0, 'the speed feedforward stays on');
                else
                    tc.verifyLessThan(rate, 0.3, 'slow at the start');
                    tc.verifyLessThan(max(abs(diff(tau, 1, 2)), [], 'all'), 3, 'no torque pulses (N m a step)');
                end
            end
        end

        function placingStartsFromWhereTheArmIs(tc)
            % letting go of the cup: the first commands stay at the arm's joints, not at the IK seed
            P = controlWParams(); A = P.arm; enums = stubData('RobotStateBus'); %#ok<NASGU>
            est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));
            est.p_WB = [0; 0; 0.55]; est.q_WB = [1; 0; 0; 0]; est.gripper_q = 0;
            est.q(13:18) = planningParams().cup.q_home; q0 = est.q(13:18);
            [p0, R0] = armFk(q0, A.tcp);
            cmd = stubData('ActuatorCmdBus'); cup = stubData('CupStateBus'); fh = stubData('FootholdPlanBus');
            ee = stubData('EeRefBus'); ee.task = EeTask.GRASP; ee.q = rotm2quat(R0)'; ee.p = est.p_WB + p0; ee.t_hit = 2;
            sa = armTaskInit();
            for k = 0:100
                [cmd, sa] = armTask(sa, k * P.dt, cmd, est, ee, P, fh, cup);
                tc.verifyLessThan(max(abs(cmd.q_des(13:18) - q0)), 0.005);
            end
        end

        function withoutACupTheArmFoldsSlowly(tc)
            % the pick-up is given up: from the look pose to the folded arm at 1 rad/s, and then on it
            P = controlWParams(); fold = [0; 0.1; -0.1; 0; 0; 0];
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
            est.p_WB = [0; 0; 0.55]; est.q_WB = [1; 0; 0; 0]; est.gripper_q = 0.8;
            q0 = [-0.7; 1.3; -1.2; 0.4; 0; 0]; est.q(13:18) = q0; [p0, R0] = armFk(q0, P.arm.tcp);
            cmd0 = stubData('ActuatorCmdBus'); cmd0.q_des(13:18) = fold; cup = stubData('CupStateBus'); fh = stubData('FootholdPlanBus');
            ee = stubData('EeRefBus'); ee.task = EeTask.GRASP; ee.q = rotm2quat(R0)'; ee.p = est.p_WB + p0; ee.t_hit = 0;
            sa = armTaskInit();
            [cmd, sa] = armTask(sa, 0, cmd0, est, ee, P, fh, cup);
            last = cmd.q_des(13:18); rate = 0; ee.task = EeTask.POSTURE;
            for k = 1:1500
                [cmd, sa] = armTask(sa, k * P.dt, cmd0, est, ee, P, fh, cup);
                rate = max(rate, max(abs(cmd.q_des(13:18) - last)) / P.dt); last = cmd.q_des(13:18);
            end
            tc.verifyLessThan(rate, 1.01); tc.verifyEqual(last, fold, 'AbsTol', 1e-9);
        end

        function noCupIsNoEmergency(tc)
            P = missionParams();
            m = missionCmd(MissionMode.FAILED, 5, P, 0, 0);
            tc.verifyFalse(logical(m.estop)); tc.verifyEqual(m.goal_pose(:), P.approach(:)); tc.verifyEqual(m.gait, GaitType.STAND);
            tc.verifyTrue(logical(missionCmd(MissionMode.FAILED, 5, P, 0, 1).estop), 'controller unhealthy');
        end

        function goesToTheNewestPositionOfTheCup(tc)
            % the cup's position gets better while the hand moves to the pre-grasp point; another
            % object further away is not followed
            K = planningParams(); G = K.grasp; cup = [0.55; -0.5; 0.72];
            for far = [false true]
                est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', ObjectId.CUP);
                off = [0.017; 0.02; 0]; if far, off = [0.1; 0.05; 0]; end
                obj = struct('p', [cup + off zeros(3, 2)], 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', [true; false; false], 'confidence', [1; 0; 0]);
                g = graspPlanInit(); ee = K.tpl.ee; t = 0; p = [];
                while g.phase < 3 && t < 20
                    if g.phase == 1, obj.p(:, 1) = cup; end
                    [ee, g] = graspPlan(g, t, est, obj, G, ee); t = t + G.dt;
                    p(:, end + 1) = ee.p; %#ok<AGROW>
                end
                [ee, g] = graspPlan(g, t, est, obj, G, ee); %#ok<ASGLU>
                want = cup; if far, want = cup + off; end
                tc.verifyEqual(ee.p, want, 'AbsTol', 1e-9);
                tc.verifyLessThan(max(vecnorm(diff(p, 1, 2))) / G.dt, 1, 'no jump of the hand');
            end
        end

        function waitsUntilTheCameraHasTheCup(tc)
            K = planningParams(); G = K.grasp;
            est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', ObjectId.CUP);
            obj = struct('p', zeros(3, 3), 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', false(3, 1), 'confidence', zeros(3, 1));
            g = graspPlanInit(); ee = K.tpl.ee;
            for t = 0:G.dt:10
                [ee, g] = graspPlan(g, t, est, obj, G, ee);
            end
            tc.verifyEqual(g.phase, 0);
        end
    end
end