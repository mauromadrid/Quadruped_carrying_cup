classdef tGraspPlan < matlab.unittest.TestCase
    % graspPlan (CUP-08): look, pre-grasp, in, close, lift, carry position; hand upright at the cup.
    methods (Test)
        function goesThroughThePhasesToTheCup(tc)
            K = planningParams(); G = K.grasp;
            est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8);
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
                sa = armTaskInit(); ee.t_hit = phase; ee.twist = [v; zeros(3, 1)]; worst = 0; still = 0; rate = 0; last = q0;
                for k = 0:249
                    t = k * P.dt;
                    if mod(k, 10) == 0, ee.p = est.p_WB + p0 + v * t; end
                    [cmd, sa, info] = armTask(sa, t, cmd, est, ee, P, fh, cup);
                    if k == 0 && phase == 5, sa.qik = q0; sa.q = q0; end    % already on the path
                    if k > 50, worst = max(worst, norm(armFk(cmd.q_des(13:18), A.tcp) - (ee.p - est.p_WB))); still = still + ~any(cmd.qd_des(13:18)); end
                    if k < 25, rate = max(rate, max(abs(cmd.q_des(13:18) - last)) / P.dt); end
                    last = cmd.q_des(13:18);
                end
                if phase == 5
                    tc.verifyLessThan(worst, 0.002, 'the command is on the path');
                    tc.verifyEqual(still, 0, 'the speed feedforward stays on');
                else
                    tc.verifyLessThan(rate, 0.3, 'slow at the start');
                end
            end
        end

        function goesToTheNewestPositionOfTheCup(tc)
            % the cup's position gets better while the hand moves to the pre-grasp point; another
            % object further away is not followed
            K = planningParams(); G = K.grasp; cup = [0.55; -0.5; 0.72];
            for far = [false true]
                est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8);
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
            est = struct('p_WB', [0; 0; 0.55], 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8);
            obj = struct('p', zeros(3, 3), 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', false(3, 1), 'confidence', zeros(3, 1));
            g = graspPlanInit(); ee = K.tpl.ee;
            for t = 0:G.dt:10
                [ee, g] = graspPlan(g, t, est, obj, G, ee);
            end
            tc.verifyEqual(g.phase, 0);
        end
    end
end