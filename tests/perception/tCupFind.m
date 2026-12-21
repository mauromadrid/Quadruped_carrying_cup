classdef tCupFind < matlab.unittest.TestCase
    % cupFind (CUP-08): the cup on its pedestal, seen by the wrist depth camera.
    methods (Test)
        function findsTheCupFromTheLookPose(tc)
            [P, Pp, est, gg, truth] = tCupFind.scene([0.55 -0.50 0.69 0]);
            obj = tCupFind.noObjects();
            s = struct('n', 0, 'p', zeros(3, 1));
            r = RandStream('mt19937ar', 'Seed', 1);
            for k = 1:5
                wd = plantWristDepth(gg, false, P, randn(r, 120, 160));
                [o, s] = cupFind(s, wd, est, obj, Pp.cup);
            end
            tc.verifyTrue(o.seen(1));
            tc.verifyLessThan(norm(o.p(:, 1) - truth), 0.015, 'within the grasp tolerance with margin');
        end

        function aPedestalAloneIsNotACup(tc)
            [P, Pp, est, gg] = tCupFind.scene([0.55 -0.50 0.69 0]);
            wd = plantWristDepth(gg, true, P, zeros(120, 160));   % latched: the cup is in the hand, not drawn
            s = struct('n', 0, 'p', zeros(3, 1));
            [o, s] = cupFind(s, wd, est, tCupFind.noObjects(), Pp.cup);
            tc.verifyFalse(o.seen(1));
            tc.verifyEqual(s.n, 0);
        end
    end
    methods (Static)
        function [P, Pp, est, gg, truth] = scene(ped)
            p = defaultParams();
            P = plantParams(); P.pick = true; P.ped = ped;
            Pp = perceptionParams(); K = planningParams(); A = armTaskParams();
            pB = [0; 0; 0.55];
            truth = [ped(1); ped(2); ped(3) + p.cup.grip_height];
            est = struct('p_WB', pB, 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8);
            g = graspPlanInit();
            [~, g] = graspPlan(g, 0, est, tCupFind.noObjects(), K.grasp, K.tpl.ee);
            q = [-1 1.0 -1.0 0 0 0]';
            for it = 1:300
                q = armIkStep(q, g.p1 - pB, quat2rotm(g.q1'), zeros(3, 1), zeros(3, 1), A.tcp, 1);
                q = min(max(q, A.q_min), A.q_max);
            end
            [pp, R] = armFk(q, A.tcp);
            gg.state.p_tcp = pB + pp; gg.state.q_tcp = rotm2quat(R)';
            est.p_tcp = gg.state.p_tcp; est.q_tcp = gg.state.q_tcp;
        end
        function obj = noObjects()
            obj = struct('p', zeros(3, 3), 'q', repmat([1; 0; 0; 0], 1, 3), 'seen', false(3, 1), 'confidence', zeros(3, 1));
        end
    end
end