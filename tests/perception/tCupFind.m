classdef tCupFind < matlab.unittest.TestCase
    % cupFind (CUP-08): the cup on its pedestal, seen by the wrist depth camera.
    properties
        enums                       % keeps the dictionary's enums loaded (ObjectId)
    end
    methods (TestClassSetup)
        function loadEnums(tc)
            tc.enums = stubData('RobotStateBus');
        end
    end
    methods (Test)
        function findsTheCupFromTheLookPose(tc)
            [P, Pp, est, gg, truth] = tCupFind.scene([0.55 -0.50 0.69 0]);
            obj = tCupFind.noObjects();
            s = cupFindInit();
            r = RandStream('mt19937ar', 'Seed', 1);
            for k = 1:5
                wd = plantWristDepth(gg, false, P, randn(r, 120, 160));
                [o, s] = cupFind(s, wd, est, obj, Pp.cup);
            end
            tc.verifyTrue(o.seen(1));
            tc.verifyLessThan(norm(o.p(:, 1) - truth), 0.015, 'within the grasp tolerance with margin');
        end

        function aFewWrongSightingsDoNotMoveTheCup(tc)
            [P, Pp, est, gg, truth] = tCupFind.scene([0.55 -0.50 0.69 0]);
            wd = plantWristDepth(gg, false, P, zeros(120, 160)); s = cupFindInit(); o = tCupFind.noObjects();
            for k = 1:10, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            e2 = est; e2.p_tcp = est.p_tcp + [-0.04; 0.04; 0];            % the same picture, seen 5.7 cm away
            for k = 1:3, [o, s] = cupFind(s, wd, e2, o, Pp.cup); end
            tc.verifyTrue(o.seen(1));
            tc.verifyLessThan(norm(o.p(:, 1) - truth), 0.015, 'three wrong ones against ten: ignored');
            for k = 1:9, [o, s] = cupFind(s, wd, e2, o, Pp.cup); end
            tc.verifyLessThan(norm(o.p(:, 1) - truth - [-0.04; 0.04; 0]), 0.015, 'the cup has really moved: followed');
            s = cupFindInit();                                             % a wrong start is left behind quickly
            for k = 1:3, [~, s] = cupFind(s, wd, e2, o, Pp.cup); end
            for k = 1:4, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            tc.verifyLessThan(norm(o.p(:, 1) - truth), 0.015);
        end

        function aCupThatIsGoneIsForgotten(tc)
            [P, Pp, est, gg, truth] = tCupFind.scene([0.55 -0.50 0.69 0]);
            wd = plantWristDepth(gg, false, P, zeros(120, 160)); s = cupFindInit(); o = tCupFind.noObjects();
            for k = 1:10, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            wd = plantWristDepth(gg, true, P, zeros(120, 160));            % the pedestal without the cup
            for k = 1:9, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            tc.verifyTrue(o.seen(1), 'not after a few bad frames');
            [o, s] = cupFind(s, wd, est, o, Pp.cup);
            tc.verifyFalse(o.seen(1));
            tc.verifyLessThan(norm(o.p(:, 1) - truth), 0.015, 'the last position stays');
            wd = plantWristDepth(gg, false, P, zeros(120, 160));
            for k = 1:3, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            tc.verifyTrue(o.seen(1));
            gg.state.q_tcp = rotm2quat(diag([-1 -1 1]) * quat2rotm(gg.state.q_tcp'))'; est.q_tcp = gg.state.q_tcp;   % looking away
            wd = plantWristDepth(gg, false, P, zeros(120, 160));
            for k = 1:30, [o, s] = cupFind(s, wd, est, o, Pp.cup); end
            tc.verifyTrue(o.seen(1), 'out of view: kept');
        end

        function aPedestalAloneIsNotACup(tc)
            [P, Pp, est, gg] = tCupFind.scene([0.55 -0.50 0.69 0]);
            wd = plantWristDepth(gg, true, P, zeros(120, 160));   % latched: the cup is in the hand, not drawn
            s = cupFindInit();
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
            est = struct('p_WB', pB, 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.5; 0; 0.6], 'q_tcp', [1; 0; 0; 0], 'gripper_q', 0.8, 'held_object', ObjectId.NONE);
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