classdef tPlanningStep < matlab.unittest.TestCase
    % Gait clock, footholds and body reference of planningStep (flat ground).

    properties
        P
        est
        mission
        stairs
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = planningParams();
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            e = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
            e.q_WB = [1; 0; 0; 0];
            e.p_WB = [0; 0; tc.P.h_stand];
            e.p_feet = tc.P.p_nom + [0; 0; tc.P.h_stand];
            e.p_feet(3, :) = tc.P.r_foot;                % feet on flat ground at z = 0
            tc.est = e;
            m = stubData('MissionCmdBus');
            m.mode = MissionMode.WALK;
            m.goal_pose = [2; 0; tc.P.h_stand; 0];
            m.speed_scale = 1;
            tc.mission = m;
            tc.stairs = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
        end
    end

    methods
        function [log, s] = runFor(tc, m, T, stairs, tSeen)
            if nargin < 4, stairs = tc.stairs; tSeen = 0; end
            s = planningInit();
            n = round(T / tc.P.dt);
            log = struct('t', zeros(n, 1), 'swing', false(n, 4), 'p', zeros(n, 3), 'td', zeros(3, 4, n));
            for k = 1:n
                t = (k - 1) * tc.P.dt;
                est = tc.est;                       % the robot tracks the reference perfectly
                est.p_WB = s.p_ref; est.v_WB = s.v_ref; est.com_W = s.p_ref;
                st = tc.stairs;
                if t >= tSeen, st = stairs; end
                [g, fh, b, ~, ~, s] = planningStep(s, t, est, m, st, tc.P);
                log.t(k) = t;
                log.swing(k, :) = ~g.stance';
                log.p(k, :) = b.p_now';
                log.td(:, :, k) = fh.p_touchdown;
                log.yaw(k) = 2 * atan2(b.q_now(4), b.q_now(1));
            end
        end
    end

    methods (Test)
        function standHasNoSwing(tc)
            m = tc.mission;
            m.gait = GaitType.STAND;
            log = tc.runFor(m, 2);
            tc.verifyFalse(any(log.swing(:)));
            tc.verifyEqual(log.p(end, 1:2), [0 0], 'AbsTol', 1e-12);
        end

        function trotSwingsDiagonalPairs(tc)
            m = tc.mission;
            m.gait = GaitType.TROT;
            log = tc.runFor(m, 3);
            k = log.t > 0.5;
            sw = log.swing(k, :);
            tc.verifyEqual(sw(:, 1), sw(:, 4));            % FR with RL
            tc.verifyEqual(sw(:, 2), sw(:, 3));            % FL with RR
            tc.verifyFalse(any(sw(:, 1) & sw(:, 2)));
            tc.verifyEqual(mean(sw(:)), 0.5, 'AbsTol', 0.05);
        end

        function crawlSwingsOneLegAtATime(tc)
            m = tc.mission;
            m.gait = GaitType.CRAWL;
            log = tc.runFor(m, 6);
            tc.verifyLessThanOrEqual(max(sum(log.swing, 2)), 1);
            tc.verifyTrue(all(any(log.swing, 1)));
        end

        function cupGoesDownStairsWithSlowerSwings(tc)
            % stands until the cup is in place, then 0.42 s swings with the
            % goal down the stairs (seen from the start or mid-crawl), 0.32 s up
            m = tc.mission;
            m.gait = GaitType.CRAWL;
            m.ee_task = EeTask.CARRY_CUP;
            m.goal_pose(1) = 20;
            st = tc.stairs; st.detected = true;
            for c = [-1 1 -1; 0 0 8; 0.42 0.32 0.42]
                st.direction = [c(1); 0];
                log = tc.runFor(m, 16, st, c(2));
                tc.verifyFalse(any(any(log.swing(log.t < tc.P.cup.t_deploy + tc.P.cup.t_settle, :))));
                tc.verifyLessThanOrEqual(max(sum(log.swing, 2)), 1);
                d = diff([false(1, 4); log.swing; false(1, 4)]);
                for i = 1:4
                    n = find(d(:, i) == -1) - find(d(:, i) == 1);
                    tc.verifyGreaterThan(numel(n), 2);
                    tc.verifyGreaterThan(min(n(1:end-1)) * tc.P.dt, 0.29);     % no swing cut short or entered halfway
                    tc.verifyEqual(n(end-1) * tc.P.dt, c(3), 'AbsTol', 0.021);
                end
            end
        end
        function bodyMovesTowardGoalWithinSpeedLimit(tc)
            m = tc.mission;
            m.gait = GaitType.TROT;
            log = tc.runFor(m, 4);
            v = diff(log.p(:, 1)) / tc.P.dt;
            tc.verifyLessThanOrEqual(max(v), tc.P.trot.vmax + 1e-9);
            tc.verifyGreaterThan(log.p(end, 1), 1.0);
            tc.verifyEqual(log.p(end, 2), 0, 'AbsTol', 1e-9);
        end

        function scanSweepsBodyYawWithoutStepping(tc)
            m = tc.mission;
            m.mode = MissionMode.SCAN;
            log = tc.runFor(m, 6);
            tc.verifyFalse(any(log.swing(:)));
            tc.verifyEqual(max(abs(log.yaw)), tc.P.scan_yaw, 'RelTol', 0.02);
            tc.verifyEqual(log.p(end, 1:2), [0 0], 'AbsTol', 1e-12);
        end

        function footholdsOnTheGroundAheadWhenWalking(tc)
            m = tc.mission;
            m.gait = GaitType.TROT;
            log = tc.runFor(m, 3);
            td = log.td(:, :, end);
            tc.verifyEqual(td(3, :), tc.P.r_foot * ones(1, 4), 'AbsTol', 1e-12);
            sw = log.swing(end, :);                 % legs in the air aim ahead of their stance spot;
            tc.assumeTrue(any(sw));                 % stance legs keep the foothold they landed on
            tc.verifyGreaterThan(td(1, sw) - log.p(end, 1), tc.P.p_nom(1, sw));
        end
    end
end