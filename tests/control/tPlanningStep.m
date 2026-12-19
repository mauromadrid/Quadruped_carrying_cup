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
                log.v(k, :) = b.v_now';
                log.dx(k, :) = (b.x_ref(4:5, 3) - b.x_ref(4:5, 2))' / tc.P.dt_mpc - mean(b.x_ref(10:11, 2:3), 2)';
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

        function crawlSpeedReferenceMatchesTheBodyShift(tc)
            % the body shifts over each support triangle: its speed reference is
            % the slope of its position reference, now and in the MPC horizon
            m = tc.mission; m.gait = GaitType.CRAWL;
            log = tc.runFor(m, 8);
            slope = diff(log.p(:, 1:2)) / tc.P.dt;
            vMid = (log.v(1:end-1, 1:2) + log.v(2:end, 1:2)) / 2;
            k = log.t(1:end-1) > 1;
            tc.verifyGreaterThan(max(abs(slope(k, 2))), 0.1);          % it does shift
            % when the goal changes the acceleration steps inside one sample
            tc.verifyLessThan(rms(slope(k, :) - vMid(k, :), 'all'), 0.01);
            tc.verifyLessThan(rms(log.dx(k, :), 'all'), 0.03);
        end
        function cupGoesDownStairsWithSlowerSwings(tc)
            % stands until the cup is in place, then 0.50 s swings with the
            % goal down the stairs (seen from the start or mid-crawl), 0.32 s up
            m = tc.mission;
            m.gait = GaitType.CRAWL;
            m.ee_task = EeTask.CARRY_CUP;
            m.goal_pose(1) = 20;
            st = tc.stairs; st.detected = true;
            for c = [-1 1 -1; 0 0 8; 0.50 0.32 0.50]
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

        function firstStepOntoTheStairsIsNotLong(tc)
            for x1 = 0.90:0.05:1.20                     % first riser
                d = firstSteps(tc, x1, tc.P);
                tc.verifyEqual(nnz(d > 0), 4);          % every leg gets onto the stairs
                tc.verifyLessThan(max(d), 0.43, sprintf('first riser at %.2f m', x1));
            end
        end

        function frontKneesStayBentOntoTheStairs(tc)
            for x1 = 0.90:0.05:1.20                     % first riser
                [~, knee] = firstSteps(tc, x1, tc.P);
                % joint stop at -0.43. This is at the body reference; in the flights (seed 12 up)
                % the straightest front calf is -0.77 to -0.75 for every shift speed tried.
                tc.verifyLessThan(knee, -0.7, sprintf('first riser at %.2f m', x1));
            end
        end

        function swingKeepsItsTread(tc)
            P = tc.P;
            tc.verifyEqual(treadFlips(tc, P), 0);
            P.fh_hold_tread = false;
            tc.verifyGreaterThan(treadFlips(tc, P), 0);     % the case does test the rule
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

function [d, knee] = firstSteps(tc, x1, P)
% Length along x of each leg's planned step from the bottom landing onto the
% stairs, and the straightest front knee (rad) of a standing leg at the body reference.
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [x1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [x1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28;
m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose(1) = 4;
s = planningInit(); est = tc.est; d = zeros(1, 4); pTd = est.p_feet; was = true(4, 1); knee = -inf;
for k = 1:round(26 / P.dt)
    t = (k - 1) * P.dt;
    est.p_WB = s.p_ref; est.v_WB = s.v_ref; est.com_W = s.p_ref;
    if ~s.init, est.p_WB = tc.est.p_WB; est.com_W = est.p_WB; end
    [g, fh, body, ~, ~, s] = planningStep(s, t, est, m, st, P);
    for i = 1:4
        if ~g.stance(i), pTd(:, i) = fh.p_touchdown(:, i); end
        if g.stance(i) && ~was(i)                    % landed
            x0 = est.p_feet(1, i); est.p_feet(:, i) = pTd(:, i);
            if d(i) == 0 && x0 < x1 && est.p_feet(1, i) > x1, d(i) = est.p_feet(1, i) - x0; end
        end
    end
    for i = 1:2                                      % after the landed feet have moved
        if g.stance(i)
            q = legIK(quatToR(body.q_now)' * (est.p_feet(:, i) - body.p_now), i);
            knee = max(knee, q(3));
        end
    end
    was = g.stance(:);
end
end

function n = treadFlips(tc, P)
% Times a target changes tread during a swing: crawl down six steps, with
% the body speed swaying against its reference.
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28;
m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose = [-1; 0; P.h_stand; 0];
s = planningInit(); est = tc.est; n = 0; zPrev = zeros(1, 4); pTd = est.p_feet; was = true(4, 1);
d = [3.2; 0; 1.02];
est.p_WB = est.p_WB(:) + d; est.com_W = est.com_W(:) + d; est.p_feet = est.p_feet + d; pTd = est.p_feet;
for k = 1:round(40 / P.dt)
    t = (k - 1) * P.dt;
    if s.init, est.p_WB = s.p_ref; est.com_W = s.p_ref; end
    est.v_WB = s.v_ref + [0.15 * sin(2 * pi * 3 * t); 0; 0];
    [g, fh, ~, ~, ~, s] = planningStep(s, t, est, m, st, P);
    for i = 1:4
        if ~g.stance(i)
            n = n + (~was(i) && abs(fh.p_touchdown(3, i) - zPrev(i)) > P.step_dz);
            zPrev(i) = fh.p_touchdown(3, i);
            pTd(:, i) = fh.p_touchdown(:, i);
        elseif ~was(i)
            est.p_feet(:, i) = pTd(:, i);
        end
    end
    was = g.stance(:);
end
end
