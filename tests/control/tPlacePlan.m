classdef tPlacePlan < matlab.unittest.TestCase
    % placePlan: the cup goes back to its spot upright and smoothly, the hand opens there and leaves.
    methods (Test)
        function putsTheCupBack(tc)
            enums = stubData('RobotStateBus'); %#ok<NASGU>
            K = planningParams(); G = K.place;
            cup = [0.55; -0.5; 0.72]; drift = [0.015; -0.015; 0.022];
            spot = [cup(1:2); cup(3) - 0.03];                     % pick-up: feet spheres at 0.03 m
            est = struct('p_WB', [0.1; 0; 0.55] + drift, 'q_WB', [1; 0; 0; 0], 'p_tcp', [0.6; 0; 0.75], ...
                'q_tcp', [1; 0; 0; 0], 'gripper_q', 0, 'p_feet', repmat([0; 0; 0.03 + drift(3)], 1, 4));
            g = placePlanInit(); ee = K.tpl.ee; p = []; ph = []; tw = []; open = [];
            for t = 0:G.dt:20
                [ee, g] = placePlan(g, t, est, spot, G, ee);
                if ee.task == EeTask.GRASP, est.gripper_q = min(est.gripper_q + 0.05, 0.8); end
                est.p_tcp = ee.p;
                p(:, end + 1) = ee.p; ph(end + 1) = g.phase; tw(:, end + 1) = ee.twist(1:3); open(end + 1) = ee.task == EeTask.GRASP && ee.t_hit < 3; %#ok<AGROW>
                if g.phase == 3
                    tc.verifyEqual(ee.p(3) - drift(3), cup(3) + G.gap, 'AbsTol', 1e-9, 'true height, whatever the drift');
                    tc.verifyEqual(ee.p(1:2), cup(1:2), 'AbsTol', 1e-9);
                    R = quat2rotm(ee.q'); tc.verifyGreaterThan(R(3, 3), cos(deg2rad(0.1)), 'upright');
                end
            end
            tc.verifyEqual(unique(ph), 0:6);
            % the hand stuck 7 cm above the spot (joint stop): it never opens
            g = placePlanInit(); est.gripper_q = 0;
            for t = 0:G.dt:20
                [ee, g] = placePlan(g, t, est, spot, G, ee); est.p_tcp = ee.p; est.p_tcp(3) = max(ee.p(3), cup(3) + 0.07);
            end
            tc.verifyEqual(g.phase, 2); tc.verifyEqual(ee.task, EeTask.CARRY_CUP);
            tc.verifyFalse(any(open(ph < 3)), 'closed until the cup stands');
            tc.verifyTrue(all(open(ph >= 3)));
            v = diff(p, 1, 2) / G.dt;
            tc.verifyLessThan(max(vecnorm(v)), 0.5);
            tc.verifyLessThan(max(vecnorm(diff(v, 1, 2))) / G.dt, 1.5, 'gentle on the water (m/s^2)');
            tc.verifyLessThan(max(vecnorm(v(:, 1:end) - (tw(:, 1:end-1) + tw(:, 2:end)) / 2)), 0.02, 'velocity matches the path');
            lift = p(3, ph >= 5) - p(3, find(ph == 4, 1));
            tc.verifyGreaterThanOrEqual(min(lift), -1e-9);
        end
    end
end
