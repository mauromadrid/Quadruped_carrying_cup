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
                if ~st.detected                     % the feet come along, below their hips
                    est.p_feet(1:2, :) = s.p_ref(1:2) + [cos(s.yaw) -sin(s.yaw); sin(s.yaw) cos(s.yaw)] * tc.P.p_nom(1:2, :);
                end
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
        function crawlStopsWithAllFeetDown(tc)
            % asked to stand in the middle of a swing: the swing is finished, no foot lifts
            % after it, and the body's shift returns to the middle without a step
            P = tc.P; dt = P.dt; s = planningInit(); m = tc.mission; m.gait = GaitType.CRAWL;
            asked = false; tStop = NaN; p = zeros(0, 2); last = NaN;
            for k = 1:500
                t = (k - 1) * dt;
                e = tc.est; e.p_WB = s.p_ref; e.v_WB = s.v_ref; e.com_W = s.p_ref;
                e.p_feet(1:2, :) = s.p_ref(1:2) + P.p_nom(1:2, :);
                if t > 4 && ~asked && any(t >= s.t_lo + 0.1 & t < s.t_td - 0.1)
                    m.mode = MissionMode.STAND; m.gait = GaitType.STAND; asked = true; tEnd = max(s.t_td(s.t_lo < t & s.t_td > t));
                end
                [g, ~, b, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, P);
                if asked && any(~g.stance), last = t; end
                if asked && isnan(tStop) && s.gait == 0, tStop = t; end
                if asked, p(end + 1, :) = b.p_now(1:2)'; end %#ok<AGROW>
            end
            tc.verifyLessThan(last, tEnd + dt / 2, 'the swing under way is the last one');
            tc.verifyGreaterThan(last, tEnd - 2 * dt, 'and it is finished');
            tc.verifyLessThan(tStop, tEnd + 2 * dt);
            tc.verifyLessThan(max(vecnorm(diff(p), 2, 2)) / dt, 0.30, 'no step in the body path');
            tc.verifyLessThan(norm(s.shift), 1e-3, 'the body is back in the middle');
        end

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
        function bodyGoesOverTheMiddleForRearStepsGoingDown(tc)
            % with the cup: at the end of a rear foot's swing the planned body is over the middle of
            % the other three feet, and the nose goes down slowly
            P = tc.P; dt = P.dt; st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6, st.nosing(:, 1, k) = [0.6 + 0.28 * k; -0.6; 0.17 * k]; st.nosing(:, 2, k) = [0.6 + 0.28 * k; 0.6; 0.17 * k]; end
            st.riser_h(1:6) = 0.17; st.tread_d(1:5) = 0.28;
            m = tc.mission; m.mode = MissionMode.DESCEND; m.gait = GaitType.CRAWL; m.goal_pose = [0; 0; P.h_stand; 0]; m.ee_task = EeTask.CARRY_CUP;
            s = planningInit(); e = tc.est; e.contact(:) = true; e.p_WB = [3.1; 0; 1.02 + P.h_stand];
            e.p_feet(1, :) = P.p_nom(1, :) + 3.1; e.p_feet(3, :) = 1.02 + P.r_foot; e.com_W = e.p_WB;
            pTd = e.p_feet; was = true(4, 1); off = []; pit = 0;
            for k = 1:900
                [g, fh, b, ~, ~, s] = planningStep(s, (k - 1) * dt, e, m, st, P);
                for i = 1:4
                    if ~g.stance(i), pTd(:, i) = fh.p_touchdown(:, i); end
                    if g.stance(i) && ~was(i)
                        o = setdiff(1:4, i);
                        if i > 2, off(end + 1) = norm(pNow(1:2) - mean(e.p_feet(1:2, o), 2)); end %#ok<AGROW>
                        e.p_feet(:, i) = pTd(:, i);
                    end
                end
                was = g.stance; pNow = b.p_now; e.p_WB = b.p_now; e.v_WB = b.v_now; e.com_W = b.p_now; pit(end + 1) = s.pitch; %#ok<AGROW>
            end
            tc.verifyGreaterThan(numel(off), 5);
            tc.verifyLessThan(max(off), 0.03);       % 0.023; with shift_rear 0.8 it was 0.052
            tc.verifyLessThan(max(-diff(pit)) / dt, P.pitch_rate_dn + 1e-6);
            tc.verifyGreaterThan(max(pit), 0.3);
        end

        function farRearFootStepsFirstGoingDown(tc)
            % on the top landing one rear foot stands 18 cm further from the edge: stepping second,
            % with the body already back, its knee folded to the stop (EKF seed 14)
            P = tc.P; dt = P.dt; st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6, st.nosing(:, 1, k) = [0.7 + 0.28 * k; -0.6; 0.17 * k]; st.nosing(:, 2, k) = [0.7 + 0.28 * k; 0.6; 0.17 * k]; end
            st.riser_h(1:6) = 0.17; st.tread_d(1:5) = 0.28;
            x = [2.73 2.55; 2.55 2.55; 2.55 2.73; 2.73 2.55]; goal = [0 0 0 4.5]; want = [3 4 4 4]; order = {[3 1 4 2], [4 2 3 1], [4 2 3 1], [4 2 3 1]};
            for c = 1:4                                    % right one far, both level, left one far, right one far but walking on
                m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose = [goal(c); 0; P.h_stand; 0]; m.ee_task = EeTask.CARRY_CUP;
                s = planningInit(); s.cup.ready = true; e = tc.est; e.contact(:) = true; e.p_WB = [2.97; 0; 1.02 + P.h_stand];
                e.p_feet = P.p_nom + [2.97; 0; 0]; e.p_feet(3, :) = 1.02 + P.r_foot; e.p_feet(1, 3:4) = x(c, :); e.com_W = e.p_WB;
                Pc = P; Pc.hold_max = 0; seq = []; was = true(4, 1); pTd = e.p_feet;
                for k = 1:400
                    [g, fh, b, ~, ~, s] = planningStep(s, (k - 1) * dt, e, m, st, Pc);
                    for i = 1:4
                        if ~g.stance(i), pTd(:, i) = fh.p_touchdown(:, i); end
                        if g.stance(i) && ~was(i), e.p_feet(:, i) = pTd(:, i); end
                        if ~g.stance(i) && was(i), seq(end + 1) = i; end %#ok<AGROW>
                    end
                    was = g.stance; e.p_WB = b.p_now; e.v_WB = b.v_now; e.com_W = b.p_now;
                    if numel(seq) == 4, break, end
                end
                tc.verifyEqual(seq(1), want(c)); tc.verifyEqual(seq, order{c});
            end
        end

        function gaitsHaveTheSameFields(tc)
            % the planner copies one gait struct onto another: other fields, or another order, and
            % the Simulink build fails, which plain MATLAB does not notice
            for g = {'crawl', 'crawl_down', 'crawl_cup', 'crawl_cup_up', 'trot_st'}
                tc.verifyEqual(fieldnames(tc.P.(g{1})), fieldnames(tc.P.trot), g{1});
            end
        end

        function bodyStaysInFrontOfTheRearFeetGoingDown(tc)
            % with the cup, front left foot in the air, the other front foot only 18 cm in front of the
            % line of the rear feet (a tread away): the body goes further forward than the middle
            P = tc.P; dt = P.dt; st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6, st.nosing(:, 1, k) = [0.6 + 0.28 * k; -0.6; 0.17 * k]; st.nosing(:, 2, k) = [0.6 + 0.28 * k; 0.6; 0.17 * k]; end
            st.riser_h(1:6) = 0.17; st.tread_d(1:5) = 0.28;
            m = tc.mission; m.mode = MissionMode.DESCEND; m.gait = GaitType.CRAWL; m.goal_pose = [0; 0; P.h_stand; 0]; m.ee_task = EeTask.CARRY_CUP;
            F = [2.54 2.74 2.29 2.03; -0.27 0.24 -0.24 0.27; 1.02 1.02 0.85 0.68]; F(3, :) = F(3, :) + P.r_foot;   % seed 20 at 62.8 s
            n = [F(2, 4) - F(2, 3); F(1, 3) - F(1, 4)]; n = n / norm(n); d = zeros(1, 2);
            for c = 1:2
                Pc = P; if c == 2, Pc.crawl_cup.rear_min = 0; end
                s = planningInit(); s.slow = true; e = tc.est; e.contact(:) = true; e.p_WB = [2.36; 0; 1.02 + P.h_stand]; e.p_feet = F; e.com_W = e.p_WB; x = [];
                for k = 1:600
                    [g, ~, b, ~, ~, s] = planningStep(s, (k - 1) * dt, e, m, st, Pc);
                    e.p_WB = b.p_now; e.v_WB = b.v_now; e.com_W = b.p_now;
                    if ~g.stance(2), x = b.p_now(1:2); elseif ~isempty(x), break, end
                end
                tc.assertNotEmpty(x, 'the front left foot steps');
                d(c) = abs(n' * (x - F(1:2, 3)));
            end
            tc.log(1, sprintf('distance to the rear line %.3f m, without the rule %.3f', d));
            tc.verifyGreaterThan(d(1), d(2) + 0.015);
        end

        function nextFootWaitsForTheBodyGoingDown(tc)
            % crawl down with the cup: with the body still on the wrong side of the next
            % support triangle the foot stays down, at most P.hold_max; once it is over it, it lifts
            P = tc.P; dt = P.dt; st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6, st.nosing(:, 1, k) = [0.6 + 0.28 * k; -0.6; 0.17 * k]; st.nosing(:, 2, k) = [0.6 + 0.28 * k; 0.6; 0.17 * k]; end
            st.riser_h(1:6) = 0.17; st.tread_d(1:5) = 0.28;
            m = tc.mission; m.mode = MissionMode.DESCEND; m.gait = GaitType.CRAWL; m.goal_pose = [0; 0; P.h_stand; 0];
            tSw = nan(1, 3); len = nan(1, 3); tLift = zeros(1, 3); way = zeros(1, 3);
            for c = 1:3                                    % body over the triangle, late by 0.2 s, never there
                s = planningInit(); s.slow = true; e = tc.est; e.contact(:) = true;
                e.p_WB = [3.4; 0; 1.02 + P.h_stand]; e.p_feet(1, :) = P.p_nom(1, :) + 3.4; e.p_feet(3, :) = 1.02 + P.r_foot;
                tLift(c) = NaN; tFirst = P.crawl.t_start + 1.0; j = 0; was = true(4, 1);
                for k = 1:400
                    t = (k - 1) * dt;
                    [~, jn] = min(s.t_lo(:) + 1e6 * (s.t_lo(:) <= t));
                    off = 0.3 * (e.p_feet(1:2, 5 - jn) - e.p_WB(1:2));  % the step before: the body is there
                    if j > 0
                        off = e.p_feet(1:2, 5 - j) - e.p_WB(1:2);       % the foot diagonally opposite: well inside
                        off = 0.3 * off;
                        if c == 3 || c == 2 && t < tDue + 0.2, off = -off; end
                    end
                    e.com_W = e.p_WB + [off; 0];
                    [g, ~, ~, ~, ~, s] = planningStep(s, t, e, m, st, P);
                    if j == 0 && t > tFirst && all(g.stance)
                        [tDue, j] = min(s.t_lo); tDue = tDue - P.hold_lead; x0 = s.p_ref(1); t0 = tDue + P.hold_lead;
                    end
                    if any(~g.stance) && all(was), tSw(c) = t; end
                    if all(g.stance) && ~all(was), len(c) = t - tSw(c); end
                    was = g.stance;
                    if j > 0 && ~g.stance(j), tLift(c) = t - t0; way(c) = x0 - s.p_ref(1); break, end
                end
            end
            tc.verifyEqual(tLift(1), 0, 'AbsTol', 1.5 * dt, 'no wait when the body is there');
            tc.verifyEqual(tLift(2), 0.2, 'AbsTol', 2.5 * dt, 'waits until the body is there');
            tc.verifyEqual(tLift(3), P.hold_max, 'AbsTol', 2.5 * dt, 'but not for ever');
            tc.verifyEqual(len, (1 - P.crawl_down.duty) * P.crawl_down.period * [1 1 1], 'AbsTol', 0.021, 'the swing before keeps its length');
            tc.verifyLessThan(abs(way(3) - way(1)), 0.005, 'the path waits as well');
        end

        function cupGoesDownStairsWithSlowerSwings(tc)
            % stands until the cup is in place, then 0.50 s swings with the
            % goal down the stairs (seen from the start or mid-crawl), the
            % climb-with-cup swings (P.crawl_cup_up, 0.30 s) up
            m = tc.mission;
            m.gait = GaitType.CRAWL;
            m.ee_task = EeTask.CARRY_CUP;
            m.goal_pose(1) = 20;
            st = tc.stairs; st.detected = true;
            up = (1 - tc.P.crawl_cup_up.duty) * tc.P.crawl_cup_up.period;
            tc.P.hold_max = 0;                             % the feet stay behind in runFor: no body over them to wait for
            for c = [-1 1 -1; 0 0 8; 0.50 up 0.50]
                st.direction = [c(1); 0];
                log = tc.runFor(m, 16, st, c(2));
                tc.verifyFalse(any(any(log.swing(log.t < tc.P.cup.t_deploy + tc.P.cup.t_settle, :))));
                tc.verifyLessThanOrEqual(max(sum(log.swing, 2)), 1);
                d = diff([false(1, 4); log.swing; false(1, 4)]);
                for i = 1:4
                    n = find(d(:, i) == -1) - find(d(:, i) == 1);
                    tc.verifyGreaterThan(numel(n), 2);
                    tc.verifyGreaterThan(min(n(1:end-1)) * tc.P.dt, 0.9 * min(c(3), up));   % no swing cut short or entered halfway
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
            P.crawl_down.period = 3.2; P.crawl_down.duty = 0.9; P.crawl_down.shift_w = 7;   % the timing the case was built for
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

        function bodyTiltsNoMoreThanTheStairsGoingDown(tc)
            % commanded 52 deg on 32 deg stairs: a front foot hit the edge of its tread (S17 down, seed 18)
            P = tc.P; slope = atan2(0.17, 0.28);
            [~, tilt] = treadFlips(tc, P);
            tc.verifyLessThanOrEqual(tilt, slope + P.pitch_over + 1e-6);
            tc.verifyGreaterThan(tilt, 0.8 * slope);
            P.pitch_over = pi / 2;
            [~, tilt] = treadFlips(tc, P);
            tc.verifyGreaterThan(tilt, slope + tc.P.pitch_over + deg2rad(2));     % the limit is needed
        end

        function rearFeetFollowTheFrontFeetDown(tc)
            % both rear feet still on the landing while a front foot went to
            % the third step down (S17 down, seeds 16, 18 and 19)
            P = tc.P; gap = 0; gapOff = 0; Poff = P; Poff.leave_gap = inf;
            for dx = 0:0.07:0.21                         % start at different distances from the edge
                [~, ~, g1] = treadFlips(tc, P, dx); gap = max(gap, g1);
                [~, ~, g0] = treadFlips(tc, Poff, dx); gapOff = max(gapOff, g0);
            end
            tc.verifyLessThanOrEqual(gap, 2);
            tc.verifyGreaterThan(gapOff, 2);             % the rule is needed
        end

        function trotLeavesTheLandingRightFootFirst(tc)
            % the rear left foot left the top landing first, stayed a tread ahead of its hip
            % all the way down: the body trailed and a calf hit its stop (S17 down, trot,
            % seeds 2, 3, 7, 23). A foot that waited there then reached the floor in one 45 cm
            % step (knee 17.6 rad/s)
            P = tc.P; Poff = P; Poff.dn_leave = 0; Poff.dn_lead = 0; Plong = P; Plong.dn_floor = 0; Plong.dn_lead = 0;
            lead = 0; last = 0; first = []; firstOff = []; floorStep = 0; floorOff = 0;
            for dx = 0:0.02:0.26                         % start at different distances from the edge
                [l1, z1, f1, o1] = trotLeave(tc, P, dx);
                lead = max(lead, l1); last = max(last, z1); floorStep = max(floorStep, f1); first(end + 1) = o1; %#ok<AGROW>
                [~, ~, ~, o0] = trotLeave(tc, Poff, dx); firstOff(end + 1) = o0; %#ok<AGROW>
                [~, ~, f0] = trotLeave(tc, Plong, dx); floorOff = max(floorOff, f0);
            end
            tc.verifyEqual(first, 3 * ones(size(first)));
            tc.verifyTrue(any(firstOff == 4));                    % the rule is needed
            tc.verifyLessThanOrEqual(lead, P.dn_leave + 0.03);    % the target still moves a little in the swing
            tc.verifyLessThan(last, 0.05);                        % and nobody stays up there
            tc.verifyLessThanOrEqual(floorStep, P.dn_floor + 0.02);
            tc.verifyGreaterThan(floorOff, P.dn_floor + 0.02);    % the limit is needed
        end

        function trotLinesUpWithTheLanding(tc)
            % the right leading foot left the landing with the tread anywhere from 5 to 21 cm
            % ahead of its hip; at 5 cm the body ran ahead of its feet (S17 down, seed 23)
            Poff = tc.P; Poff.dn_lead = 0; a = []; b = [];
            for dx = 0:0.03:0.27                         % start at different distances from the edge
                [~, ~, ~, ~, a(end + 1)] = trotLeave(tc, Poff, dx); %#ok<AGROW>
                [~, ~, ~, ~, b(end + 1)] = trotLeave(tc, tc.P, dx); %#ok<AGROW>
            end
            tc.log(1, sprintf('tread ahead of the hip (cm), off: %s | on: %s', mat2str(100 * a, 3), mat2str(100 * b, 3)));
            tc.verifyGreaterThan(max(a) - min(a), 0.10);         % the adjustment is needed
            tc.verifyLessThan(max(abs(b - tc.P.dn_lead)), 0.04);   % the speed limits leave this much
        end

        function trotFrontFootWaitsForALaggingBody(tc)
            % with the body behind its plan the front feet landed almost under it, took all the load
            % and the body stopped (S17 down on the EKF, seeds 0, 13, 15, 16)
            Poff = tc.P; Poff.dn_trail = 0; on = []; off = []; zOn = [];
            for dx = 0:0.05:0.25                         % start at different distances from the edge
                [~, ~, ~, ~, ~, off(end + 1)] = trotLeave(tc, Poff, dx, 0.08); %#ok<AGROW>
                [~, zOn(end + 1), ~, ~, ~, on(end + 1)] = trotLeave(tc, tc.P, dx, 0.08); %#ok<AGROW>
            end
            tc.log(1, sprintf('front foot ahead of the body (cm), off: %s | on: %s', mat2str(100 * off, 3), mat2str(100 * on, 3)));
            tc.verifyLessThan(min(off), 0.05);                     % the rule is needed
            tc.verifyGreaterThan(min(on), tc.P.dn_trail - 0.02);
            tc.verifyLessThan(max(zOn), 0.05);                     % and nobody stays up there
        end

        function trotRearFootWaitsForALaggingBodyUphill(tc)
            % a rear foot landed under a body that lags cannot push it uphill: it stopped and
            % fell back (S17 up, 100 N push to the right). lag grows to 18 cm on the flight.
            % The path does not wait here (ref_lead_up): this body is placed behind the path, both would stand still.
            Pon = tc.P; Pon.ref_lead_up = 0; Poff = Pon; Poff.up_trail = 0; on = []; off = []; zOn = [];
            for dx = 0:0.05:0.25
                off(end + 1) = trotClimb(tc, Poff, dx, 0.18); %#ok<AGROW>
                [on(end + 1), zOn(end + 1)] = trotClimb(tc, Pon, dx, 0.18); %#ok<AGROW>
            end
            tc.log(1, sprintf('rear foot behind the body (cm), off: %s | on: %s', mat2str(100 * off, 3), mat2str(100 * on, 3)));
            tc.verifyLessThan(min(off), 0.02);                     % the rule is needed
            tc.verifyGreaterThan(min(on), tc.P.up_trail - 0.02);
            tc.verifyGreaterThan(min(zOn), 0.95);                  % and all feet reach the top
            Poff = tc.P; Poff.up_trail = 0; on = trotClimb(tc, tc.P, 0, 0.05); off = trotClimb(tc, Poff, 0, 0.05);
            tc.verifyEqual(on, off);                               % nothing changes in a normal climb
        end

        function trotStepsSidewaysToCatchTheBody(tc)
            % the feet followed a side speed of 0.4 m/s by only 3 cm, and the sway grew (S17 up, seed 6)
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
                st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28;
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; tc.P.h_stand; 0];
            y = zeros(2, 4); P = tc.P; P.k_push = 0;             % the climb's own law only
            for c = 1:2
                s = planningInit(); e = tc.est; e.v_WB = [0; 0.4 * (c - 1); 0]; e.contact(:) = false;   % no standing feet: no prediction
                for k = 1:3
                    [~, fh, ~, ~, ~, s] = planningStep(s, (k - 1) * tc.P.dt, e, m, st, P);
                end
                left = min(max(fh.t_touchdown(:)' - 2 * tc.P.dt, 0), (1 - tc.P.trot_st.duty) * tc.P.trot_st.period);
                y(c, :) = fh.p_touchdown(2, :) - e.v_WB(2) * left;      % without the way until touchdown
            end
            tc.verifyEqual(y(2, :) - y(1, :), 0.4 * tc.P.k_lat * ones(1, 4), 'AbsTol', 0.005);
        end

        function trotClimbKeepsOffTheEdges(tc)
            % rear left foot too far back on each tread, 7 cm past the last edge only, and the
            % first step too low (S17 up, seeds 4 and 6, and every climb with the EKF)
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
                st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28; P = tc.P;
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [4; 0; P.h_stand; 0];
            s = planningInit(); e = tc.est; pTd = e.p_feet; ap = zeros(1, 4); was = true(4, 1);
            for k = 1:round(12 / P.dt)
                t = (k - 1) * P.dt;
                if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                e.v_WB = s.v_ref;
                [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, st, P);
                for i = 1:4
                    if ~g.stance(i)
                        pTd(:, i) = fh.p_touchdown(:, i); ap(i) = fh.apex_h(i);
                    elseif ~was(i)
                        x = pTd(1, i); z = floor((x - 1) / 0.28 + 1e-6) + 1;
                        if z >= 6 && e.p_feet(3, i) < 0.95
                            tc.verifyGreaterThan(x - 2.4, P.m_land_up - 1e-3);        % first step onto the top landing
                        elseif z >= 1 && z < 6
                            tc.verifyGreaterThan(x - 1 - 0.28 * (z - 1), 0.115);
                            tc.verifyGreaterThan(1 + 0.28 * z - x, P.m_riser + 0.03);
                        end
                        if e.p_feet(3, i) < 0.1 && pTd(3, i) > 0.1
                            tc.verifyEqual(ap(i), P.apex_first);
                        elseif pTd(3, i) > 0.1
                            tc.verifyEqual(ap(i), P.trot_st.apex);
                        end
                        e.p_feet(:, i) = pTd(:, i);
                    end
                end
                was = g.stance(:);
            end
            tc.verifyGreaterThan(min(e.p_feet(3, :)), 0.9);          % all feet on the top landing
        end

        function trotKeepsItsSpeedOntoTheTopLanding(tc)
            % the body slowed down while the rear feet came up, stopped leaning back over them
            % and tipped over (S17 up, seeds 1, 3, 4, 6)
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
                st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28; P = tc.P;
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; P.h_stand; 0];
            s = planningInit(); e = tc.est; pTd = e.p_feet; was = true(4, 1); vClimb = NaN; vUp = NaN; xMax = 0;
            for k = 1:round(14 / P.dt)
                t = (k - 1) * P.dt;
                if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                e.v_WB = s.v_ref;
                [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, st, P);
                for i = 1:4
                    if ~g.stance(i)
                        pTd(:, i) = fh.p_touchdown(:, i);
                    elseif ~was(i)
                        e.p_feet(:, i) = pTd(:, i);
                    end
                end
                was = g.stance(:);
                if isnan(vClimb) && s.p_ref(1) > 2, vClimb = s.v_ref(1); end
                if isnan(vUp) && min(e.p_feet(3, :)) > 0.95, vUp = s.v_ref(1); end
                xMax = max(xMax, s.p_ref(1));
            end
            tc.log(1, sprintf('climbing %.2f m/s, all feet up %.2f m/s, furthest %.3f, end %.3f m', vClimb, vUp, xMax, s.p_ref(1)));
            tc.verifyGreaterThan(vUp, 0.8 * vClimb);
            tc.verifyLessThan(xMax, 3.02);                           % and stops at the goal
            tc.verifyEqual(s.p_ref(1), 3, 'AbsTol', 0.02);
        end

        function trotReferenceFollowsTheBodySideways(tc)
            % pulling the body back to the line leaned it over: 17 deg (S17 up, seeds 1, 2, 6)
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
                st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28; P = tc.P;
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; P.h_stand; 0];
            for up = [true false]                       % on the stairs, and on the flat without stairs
                sm = st; sm.detected = up; s = planningInit(); e = tc.est; b = tc.P.tpl.body;
                for k = 1:round(2 / P.dt)
                    if s.init, e.p_WB = s.p_ref - [0; 0.1 * (k * P.dt > 1); 0]; e.com_W = e.p_WB; end
                    if s.init && k * P.dt > 1, e.p_WB(2) = -0.1; end
                    [~, ~, b, ~, ~, s] = planningStep(s, (k - 1) * P.dt, e, m, sm, P);
                end
                off = b.p_now(2) - e.p_WB(2);
                if up, tc.verifyLessThan(abs(off), P.ref_side + 0.005); else, tc.verifyGreaterThan(off, 0.07); end
            end
        end

        function pathWaitsForAStuckBodyUphill(tc)
            % pushed with 300 N the body stopped on the climb, the path ran on up to 1 m ahead and
            % the front feet landed where they carried nothing
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            P = tc.P; m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; P.h_stand; 0]; st.tread_d(1:5) = 0.28;
            for i = 1:6
                st.riser_h(i) = 0.17;
                st.nosing(:, 1, i) = [0.3 + 0.28 * (i - 1); -0.53; 0.17 * i];
                st.nosing(:, 2, i) = [0.3 + 0.28 * (i - 1); 0.54; 0.17 * i];
            end
            s = planningInit(); e = tc.est; lead = 0;
            for k = 1:round(4 / P.dt)
                t = (k - 1) * P.dt;
                if s.init && t < 2, e.p_WB = s.p_ref; e.com_W = e.p_WB; end      % follows, then stuck from 2 s on
                [~, ~, b, ~, ~, s] = planningStep(s, t, e, m, st, P);
                if t > 2, lead = max(lead, b.p_now(1) - e.p_WB(1)); end
            end
            tc.verifyLessThan(lead, P.ref_lead_up + 0.02);
        end

        function pathIgnoresAPartialViewOfTheStairs(tc)
            % the lidar saw 0.65 m of the 1.07 m for 0.1 s: the path jumped by 21 cm, away from an
            % edge that is not there (S17 up, EKF, seed 5). The real edge still holds it back
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            P = tc.P; m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; P.h_stand; 0]; st.tread_d(1:5) = 0.28;
            for yBody = [-0.11 -0.40]
                s = planningInit(); e = tc.est; y = [];
                for k = 1:round(3 / P.dt)
                    t = (k - 1) * P.dt; lo = -0.53; if t > 2 && t < 2.1, lo = -0.22; end
                    for i = 1:6
                        st.riser_h(i) = 0.17;
                        st.nosing(:, 1, i) = [0.3 + 0.28 * (i - 1); lo; 0.17 * i];
                        st.nosing(:, 2, i) = [0.3 + 0.28 * (i - 1); 0.54; 0.17 * i];
                    end
                    if s.init, e.p_WB = s.p_ref; e.p_WB(2) = yBody * min(t, 1); e.com_W = e.p_WB; end
                    [~, ~, b, ~, ~, s] = planningStep(s, t, e, m, st, P);
                    y(end + 1) = b.p_now(2); %#ok<AGROW>
                end
                if yBody > -0.2
                    tc.verifyLessThan(max(abs(diff(y(round(1.9 / P.dt):round(2.3 / P.dt))))), 0.01);
                else
                    tc.verifyGreaterThan(min(y), -0.53 + P.ref_edge - 0.01);   % the body does not drag it over the limit
                end
            end
        end

        function trotStepsTowardThePush(tc)
            % 400 N for 0.2 s from the side: the feet landed in their usual places and it fell
            % (this law still acts along the way, and sideways once stairs are in sight)
            P = tc.P; P.s2s = 0; m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [5; 0; P.h_stand; 0];
            for push = [0 0.15 0.8 -0.8; 0 0 0 0]                % side speed after 1 s (m/s): none, normal sway, pushes
                s = planningInit(); e = tc.est; got = nan(1, 4); v = push(1);
                for k = 1:round(1.6 / P.dt)
                    t = (k - 1) * P.dt;
                    if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                    e.v_WB = s.v_ref; e.contact(:) = false;
                    if t > 1, e.v_WB(2) = v; e.p_WB(2) = v * (t - 1); end
                    e.p_feet(1:2, :) = e.p_WB(1:2) + P.p_nom(1:2, :);          % lift off below their hips
                    [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, P);
                    for i = 1:4, if t > 1 && ~g.stance(i), got(i) = fh.p_touchdown(2, i) - e.p_WB(2) - v * (fh.t_touchdown(i) - t) - P.p_nom(2, i); end, end
                end
                if abs(v) < 0.2, tc.verifyLessThan(max(abs(got)), 0.035);
                else
                    tc.verifyGreaterThan(min(got * sign(v)), 0.09);          % all four, toward the push
                    tc.verifyLessThan(max(got * sign(v)), 0.20);
                end
            end
        end

        function trotAnswersALeftoverRoll(tc)
            % the MPC takes a roll left over from the last step out itself (35 % is left after a step, 99 %
            % before it knew the torque of a body beside its feet): the feet hardly answer it any more.
            % With the old gains they overdid it and the cup emptied (300 N, flat, EKF)
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [5; 0; tc.P.h_stand; 0];
            Poff = tc.P; Poff.s2s = 0; Ps = {tc.P, Poff}; y = zeros(2, 3); roll = deg2rad([0 4 -4]);
            for c = 1:2
                for a = 1:3
                    P = Ps{c}; s = planningInit(); e = tc.est;
                    for k = 1:round(1.2 / P.dt)
                        t = (k - 1) * P.dt;
                        if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                        e.v_WB = s.v_ref; e.contact(:) = true;
                        if t > 1, e.q_WB = [cos(roll(a) / 2); sin(roll(a) / 2); 0; 0]; end
                        e.p_feet(1:2, :) = e.p_WB(1:2) + P.p_nom(1:2, :);
                        [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, P);
                    end
                    sw = find(~g.stance(:)); y(c, a) = mean(fh.p_touchdown(2, sw));
                end
            end
            tc.verifyLessThan(abs(y(1, 2:3) - y(1, 1)), 0.03);
            tc.verifyEqual(y(1, 2) - y(1, 1), y(1, 1) - y(1, 3), 'AbsTol', 1e-3);   % the same to both sides
            tc.verifyEqual(y(2, 2:3), y(2, [1 1]), 'AbsTol', 1e-6);          % the old law does not see it
            % and at any speed to the side the body is pushed to, within the legs' reach
            P = tc.P;
            for v = [0.4 -0.4 1.5 -1.5]
                s = planningInit(); e = tc.est;
                for k = 1:round(1.2 / P.dt)
                    t = (k - 1) * P.dt;
                    if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                    e.v_WB = s.v_ref; if t > 1, e.v_WB(2) = v; e.p_WB(2) = v * (t - 1); end
                    e.p_feet(1:2, :) = e.p_WB(1:2) + P.p_nom(1:2, :);
                    [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, P);
                end
                for i = find(~g.stance(:))'
                    out = fh.p_touchdown(2, i) - e.p_WB(2) - v * (fh.t_touchdown(i) - t) - P.p_nom(2, i);
                    tc.verifyGreaterThan(out * sign(v), min(0.04 * abs(v), 0.03)); tc.verifyLessThan(abs(out), max(P.reach_push) + 0.01);
                end
            end
        end

        function trotCatchingStepIsNotTooLong(tc)
            % feet that moved 0.42 to 0.55 m past the body in one swing took the knees to 15 to 19 rad/s
            P = tc.P; m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [5; 0; P.h_stand; 0];
            for cap = [P.push_travel 9]
                s = planningInit(); e = tc.est; far = 0;
                for k = 1:round(1.6 / P.dt)
                    t = (k - 1) * P.dt;
                    if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                    e.v_WB = s.v_ref; e.contact(:) = false;
                    if t > 1, e.v_WB(2) = 1.2; e.p_WB(2) = 1.2 * (t - 1); end
                    from = P.p_nom(1:2, :) - [0; 0.25] * (t > 1);              % the feet trail the pushed body
                    e.p_feet(1:2, :) = e.p_WB(1:2) + from;
                    Q = P; Q.push_travel = cap;
                    [g, fh, ~, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, Q);
                    for i = 1:4
                        if t > 1.3 && ~g.stance(i)
                            hip = e.p_WB(1:2) + e.v_WB(1:2) * (fh.t_touchdown(i) - t);
                            far = max(far, norm(fh.p_touchdown(1:2, i) - hip - from(:, i)));
                        end
                    end
                end
                if cap < 9, tc.verifyLessThan(far, P.push_travel + 0.01); else, tc.verifyGreaterThan(far, P.push_travel + 0.05); end
            end
        end

        function feetStayOnTheStairs(tc)
            % pushed sideways on the stairs, a foot was sent past their side edge
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [-1 + 0.28 * (k - 1); -0.55; 0.17 * k];
                st.nosing(:, 2, k) = [-1 + 0.28 * (k - 1); 0.55; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28;
            m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [3; 0; tc.P.h_stand; 0];
            for side = [-1 1]
                s = planningInit(); e = tc.est; e.p_WB(1:2) = [-0.3; 0.45 * side]; e.v_WB = [0; 0.6 * side; 0]; e.contact(:) = false;
                e.p_feet(1:2, :) = e.p_WB(1:2) + tc.P.p_nom(1:2, :);
                for k = 1:3, [~, fh, ~, ~, ~, s] = planningStep(s, (k - 1) * tc.P.dt, e, m, st, tc.P); end
                tc.verifyLessThanOrEqual(max(side * fh.p_touchdown(2, :)), 0.55 - tc.P.m_side + 1e-9);
            end
        end

        function groundHeightFollowsTheStandingFeet(tc)
            % the EKF height creeps up while trotting: feet and body goals must move with it
            P = tc.P; m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [5; 0; P.h_stand; 0];
            s = planningInit(); drift = 0.03;
            for k = 1:round(3 / P.dt)
                t = (k - 1) * P.dt; e = tc.est; up = drift * min(t / 1.5, 1);
                if s.init, e.p_WB = s.p_ref; e.com_W = s.p_ref; end
                e.v_WB = s.v_ref; e.p_feet(1:2, :) = e.p_WB(1:2) + P.p_nom(1:2, :);
                e.p_feet(3, :) = P.r_foot + up; e.contact(:) = true;
                [g, fh, b, ~, ~, s] = planningStep(s, t, e, m, tc.stairs, P);
            end
            tc.verifyEqual(fh.p_touchdown(3, ~g.stance), (P.r_foot + drift) * ones(1, nnz(~g.stance)), 'AbsTol', 0.002);
            tc.verifyEqual(b.p_now(3), P.h_stand + drift, 'AbsTol', 0.004);
        end

        function trotLinesUpWithTheFirstTread(tc)
            % where the strides met the first tread was left to chance: too close to the hip and the
            % rear left knee went over its speed limit, too far and the robot leaned back (S17 up, seed 6)
            Poff = tc.P; Poff.up_lead = 0; Poff.up_ahead = 0; a = []; b = [];
            for dx = 0:0.03:0.27
                a(end + 1) = firstTread(tc, Poff, dx); %#ok<AGROW>
                b(end + 1) = firstTread(tc, tc.P, dx); %#ok<AGROW>
            end
            tc.log(1, sprintf('first tread ahead of the hip (cm), off: %s | on: %s', mat2str(100 * a, 3), mat2str(100 * b, 3)));
            tc.verifyGreaterThan(max(a) - min(a), 0.15);
            tc.verifyLessThan(max(abs(b - tc.P.up_lead)), 0.04);
        end

        function bodyHeightOnTheStairs(tc)
            % body height difference with and without P.h_back and P.h_climb, mid-flight:
            % down backward, down forward, up forward
            P0 = tc.P; P0.h_back = 0; P0.h_climb = 0; dz = zeros(1, 3);
            st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
            for k = 1:6
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
                st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
            end
            st.tread_d(1:5) = 0.28;
            c = [0 -1; pi -1; 0 4];                          % heading, goal x
            for j = 1:3
                z = zeros(1, 2);
                for v = 1:2
                    m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose = [c(j, 2); 0; tc.P.h_stand; c(j, 1)];
                    e = tc.est; e.q_WB = [cos(c(j, 1) / 2); 0; 0; sin(c(j, 1) / 2)];
                    e.p_feet(1:2, :) = cos(c(j, 1)) * e.p_feet(1:2, :);
                    e.p_feet = e.p_feet + [1.7; 0; 0.425]; s = planningInit(); Pv = tc.P; if v == 2, Pv = P0; end
                    for n = 1:150
                        e.p_WB = [1.7; 0; 0.425 + tc.P.h_stand]; e.com_W = e.p_WB;
                        [~, ~, ~, ~, ~, s] = planningStep(s, (n - 1) * tc.P.dt, e, m, st, Pv);
                    end
                    z(v) = s.p_ref(3);
                end
                dz(j) = z(1) - z(2);
            end
            tc.verifyEqual(dz, [tc.P.h_back 0 -tc.P.h_climb], 'AbsTol', 2e-3);
        end

        function climbAimsShortOfTheNextRiser(tc)
            % the feet land past their target: on the way up they aim P.aim_short
            % before the middle of the tread, still clear of the nosing
            P0 = tc.P; P0.aim_short = 0;
            [riser, nosing] = climbTargets(tc, tc.P); riser0 = climbTargets(tc, P0);
            tc.verifyGreaterThan(numel(riser), 12);
            tc.verifyEqual(min(riser) - min(riser0), tc.P.aim_short, 'AbsTol', 1e-3);
            tc.verifyGreaterThan(min(riser), 0.15);
            tc.verifyGreaterThan(min(nosing), 0.09);
        end

        function climbKeepsOffTheFirstRiser(tc)
            % last footholds on the bottom landing, for several start distances
            P0 = tc.P; P0.first_min = 0; g = inf; g0 = inf;
            for x1 = 0.90:0.05:1.20
                g = min(g, landingGap(tc, x1, tc.P)); g0 = min(g0, landingGap(tc, x1, P0));
            end
            tc.verifyGreaterThan(g, tc.P.first_min - 0.005);
            tc.verifyLessThan(g0, 0.09);                    % the case does test the rule
        end

        function footOnTheFloorDoesNotGoBackUp(tc)
            % the next foothold of a rear foot on the floor fell on the first
            % step: the body rose for it and stretched the leg to its stop
            for dx = 0:0.07:0.21
                [~, ~, ~, up] = treadFlips(tc, tc.P, dx);
                tc.verifyEqual(up, 0);
            end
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

function [near, zEnd] = trotClimb(tc, P, dx, lag)
% Trot up six steps with the body lag (m) behind its plan on the flight (it catches up at the goal).
% near: least distance of a rear foot behind the body as it lands a tread higher (m); zEnd: lowest foot at the end (m).
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [1 + dx + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [1 + dx + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28;
m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [4; 0; P.h_stand; 0];
s = planningInit(); est = tc.est; near = Inf; was = true(4, 1); pTd = est.p_feet;
for k = 1:round(16 / P.dt)
    if s.init
        x = s.p_ref(1) - dx;
        est.p_WB = s.p_ref; est.p_WB(1) = est.p_WB(1) - lag * min(max((x - 1.2) / 0.4, 0), 1) * min(max((3.6 - x) / 0.4, 0), 1);
        est.com_W = est.p_WB;
    end
    est.v_WB = s.v_ref;
    [g, fh, ~, ~, ~, s] = planningStep(s, (k - 1) * P.dt, est, m, st, P);
    for i = 1:4
        if ~g.stance(i)
            pTd(:, i) = fh.p_touchdown(:, i);
        elseif ~was(i)
            if i > 2 && pTd(3, i) > est.p_feet(3, i) + 0.1 && est.p_feet(3, i) > 0.1
                near = min(near, est.p_WB(1) - pTd(1, i));
            end
            est.p_feet(:, i) = pTd(:, i);
        end
    end
    was = g.stance(:);
end
zEnd = min(est.p_feet(3, :));
end

function [lead, zEnd, stride, first, right, near] = trotLeave(tc, P, dx, lag)
% Trot backwards down six steps. lead: furthest a leading (rear) foot's first foothold below the
% top landing lies ahead of its hip at touchdown (m). zEnd: highest foot at the end (m).
% stride: longest step from the last tread onto the floor (m). first: the leg that leaves the landing first.
% right: that distance ahead of the hip for the rear right foot alone (m).
% near: least distance of a front foot uphill of the body as it lands on a lower tread (m), the body
% lag (m) behind its plan below the top edge.
if nargin < 4, lag = 0; end
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28;
m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [-1; 0; P.h_stand; 0];
s = planningInit(); est = tc.est; lead = 0; stride = 0; first = 0; right = NaN; near = Inf; was = true(4, 1); left = false(1, 4);
d = [3.2 + dx; 0; 1.02];
est.p_WB = est.p_WB(:) + d; est.com_W = est.com_W(:) + d; est.p_feet = est.p_feet + d; pTd = est.p_feet;
for k = 1:round(12 / P.dt)
    t = (k - 1) * P.dt;
    if s.init
        est.p_WB = s.p_ref; est.p_WB(1) = est.p_WB(1) + lag * min(max((2.8 - s.p_ref(1)) / 0.3, 0), 1);
        est.com_W = est.p_WB;
    end
    est.v_WB = s.v_ref;
    [g, fh, ~, ~, ~, s] = planningStep(s, t, est, m, st, P);
    for i = 1:4
        if ~g.stance(i)
            pTd(:, i) = fh.p_touchdown(:, i);
        elseif ~was(i)
            if i <= 2 && pTd(3, i) > 0.1 && pTd(3, i) < est.p_feet(3, i) - 0.1
                near = min(near, pTd(1, i) - est.p_WB(1));
            end
            if est.p_feet(3, i) > 0.1 && pTd(3, i) < 0.1
                stride = max(stride, est.p_feet(1, i) - pTd(1, i));
            end
            est.p_feet(:, i) = pTd(:, i);
            if i > 2 && ~left(i) && pTd(3, i) < 0.95
                left(i) = true;
                if first == 0, first = i; end
                own = s.p_ref(1) + P.p_nom(1, i) * cos(s.pitch) - pTd(1, i);
                lead = max(lead, own);
                if i == 3, right = own; end
            end
        end
    end
    was = g.stance(:);
end
zEnd = max(est.p_feet(3, :));
end

function [n, tilt, gap, up] = treadFlips(tc, P, dx)
% Times a target changes tread during a swing: crawl down six steps, with
% the body speed swaying against its reference. tilt: steepest body reference (rad).
% gap: most steps from the lowest leading foot up to the lower of the two trailing feet. up: planner
% steps with a foothold above a foot that stands on the floor. dx: start this much further back.
if nargin < 3, dx = 0; end
gap = 0; up = 0;
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28;
m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose = [-1; 0; P.h_stand; 0];
s = planningInit(); est = tc.est; n = 0; tilt = 0; zPrev = zeros(1, 4); pTd = est.p_feet; was = true(4, 1);
d = [3.2 + dx; 0; 1.02];
est.p_WB = est.p_WB(:) + d; est.com_W = est.com_W(:) + d; est.p_feet = est.p_feet + d; pTd = est.p_feet;
for k = 1:round(40 / P.dt)
    t = (k - 1) * P.dt;
    if s.init, est.p_WB = s.p_ref; est.com_W = s.p_ref; end
    est.v_WB = s.v_ref + [0.15 * sin(2 * pi * 3 * t); 0; 0];
    [g, fh, ~, ~, ~, s] = planningStep(s, t, est, m, st, P);
    tilt = max(tilt, abs(s.pitch));
    z = est.p_feet(3, :) / 0.17; lead = tc.P.p_nom(1, :) < 0;        % walks down backwards
    gap = max(gap, round(min(z(~lead)) - min(z(lead))));
    up = up + any(est.p_feet(3, :) < 0.05 & fh.p_touchdown(3, :) > 0.1);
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

function [riser, nosing] = climbTargets(tc, P)
% Distance of every landing on a tread to the next riser and to the nosing behind, crawl up six steps.
x1 = 1; st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [x1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [x1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28; xr = x1 + 0.28 * (0:5);
m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose(1) = 4;
s = planningInit(); est = tc.est; pTd = est.p_feet; was = true(4, 1); riser = []; nosing = [];
for k = 1:round(36 / P.dt)
    if s.init, est.p_WB = s.p_ref; est.v_WB = s.v_ref; est.com_W = s.p_ref; end
    [g, fh, ~, ~, ~, s] = planningStep(s, (k - 1) * P.dt, est, m, st, P);
    for i = 1:4
        if ~g.stance(i), pTd(:, i) = fh.p_touchdown(:, i); end
        if g.stance(i) && ~was(i)
            est.p_feet(:, i) = pTd(:, i); x = pTd(1, i); j = sum(x >= xr);
            if j >= 1 && j <= 5, riser(end + 1) = xr(j + 1) - x; nosing(end + 1) = x - xr(j); end %#ok<AGROW>
        end
    end
    was = g.stance(:);
end
end

function g = landingGap(tc, x1, P)
% Smallest distance of a landing on the bottom landing to the first riser at x1, crawl up.
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [x1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [x1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28; m = tc.mission; m.gait = GaitType.CRAWL; m.goal_pose(1) = 4;
s = planningInit(); est = tc.est; pTd = est.p_feet; was = true(4, 1); g = inf;
for k = 1:round(26 / P.dt)
    if s.init, est.p_WB = s.p_ref; est.v_WB = s.v_ref; est.com_W = s.p_ref; end
    [gt, fh, ~, ~, ~, s] = planningStep(s, (k - 1) * P.dt, est, m, st, P);
    for i = 1:4
        if ~gt.stance(i), pTd(:, i) = fh.p_touchdown(:, i); end
        if gt.stance(i) && ~was(i)
            est.p_feet(:, i) = pTd(:, i);
            if pTd(1, i) < x1, g = min(g, x1 - pTd(1, i)); end
        end
    end
    was = gt.stance(:);
end
end

function right = firstTread(tc, P, dx)
% Trot up six steps, start dx further back: distance of the rear right foot's first foothold
% on the stairs ahead of its hip at touchdown (m).
st = tc.stairs; st.detected = true; st.n_steps = int32(6); st.direction = [1; 0]; st.landing_z = [0; 1.02];
for k = 1:6
    st.riser_h(k) = 0.17;
    st.nosing(:, 1, k) = [1 + 0.28 * (k - 1); -0.6; 0.17 * k];
    st.nosing(:, 2, k) = [1 + 0.28 * (k - 1); 0.6; 0.17 * k];
end
st.tread_d(1:5) = 0.28; right = NaN;
m = tc.mission; m.gait = GaitType.TROT; m.goal_pose = [4; 0; P.h_stand; 0];
s = planningInit(); est = tc.est; d = [-dx; 0; 0]; was = true(4, 1);
est.p_WB = est.p_WB(:) + d; est.com_W = est.com_W(:) + d; est.p_feet = est.p_feet + d; pTd = est.p_feet;
for k = 1:round(8 / P.dt)
    t = (k - 1) * P.dt;
    if s.init, est.p_WB = s.p_ref; est.com_W = s.p_ref; end
    est.v_WB = s.v_ref;
    [g, fh, ~, ~, ~, s] = planningStep(s, t, est, m, st, P);
    for i = 1:4
        if ~g.stance(i)
            pTd(:, i) = fh.p_touchdown(:, i);
        elseif ~was(i)
            est.p_feet(:, i) = pTd(:, i);
            if i == 3 && pTd(3, i) > 0.1
                right = pTd(1, i) - (s.p_ref(1) + P.p_nom(1, i) * cos(s.pitch));
                return
            end
        end
    end
    was = g.stance(:);
end
end
