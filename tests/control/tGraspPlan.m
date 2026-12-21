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