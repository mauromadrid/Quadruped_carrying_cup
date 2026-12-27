classdef tLateTouchdown < matlab.unittest.TestCase
    % Controller W with a foot still in the air at its planned touchdown: no
    % load on it, down (and slowly back to its foothold) until it touches, then stance where it landed.

    methods (Test)
        function lateFootCarriesNoLoad(tc)
            [P, s, in] = setup();
            [cmd, s] = step(s, 0.302, in, P);
            tc.verifyTrue(s.wait(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_swing * ones(3, 1));
            tc.verifyLessThan(max(abs(cmd.tau_ff(4:6))), 5);     % only joint damping, no J' f
            tc.verifyGreaterThan(max(abs(cmd.tau_ff([1:3 7:12]))), 20);
        end

        function targetGoesStraightDown(tc)
            [P, s, in] = setup();
            [c1, s] = step(s, 0.302, in, P);
            for t = 0.304:0.002:0.40, [c2, s] = step(s, t, in, P); end
            p1 = legFK(c1.q_des(4:6), 2); p2 = legFK(c2.q_des(4:6), 2);
            tc.verifyEqual(p2(1:2), p1(1:2), 'AbsTol', 2e-3);
            tc.verifyEqual(p2(3) - p1(3), -P.td_vz * 0.098, 'AbsTol', 2e-3);
        end

        function lateFootIsNotPulledBackAtOnce(tc)
            [P, s, in] = setup();
            in.est.p_feet(1, 2) = in.est.p_feet(1, 2) + 0.07;      % 7 cm past the plan
            [cmd, s] = step(s, 0.302, in, P);
            p = in.est.p_WB + legFK(cmd.q_des(4:6), 2);
            tc.verifyTrue(s.wait(2));
            tc.verifyEqual(p(1:2), in.est.p_feet(1:2, 2), 'AbsTol', 2e-3);
        end

        function lateFootComesBackWhileItLowers(tc)
            % 6 cm past its foothold: back at P.v_back and no further; 15 cm past it, or 6 cm short: left there
            [P, s0, in0] = setup();
            for d = [0.06 0.15 -0.06]
                in = in0; s = s0;
                s.p_lo(2, 2) = s.p_tgt(2, 2) - 0.30;          % a swing to the left
                in.est.p_feet(2, 2) = in.est.p_feet(2, 2) + d;
                for t = 0.302:0.002:0.352, [cmd, s] = step(s, t, in, P); end
                p = in.est.p_WB + legFK(cmd.q_des(4:6), 2);
                moved = (d > 0 && d < P.back_max) * P.v_back * 0.05;
                tc.verifyEqual(p(2), in.est.p_feet(2, 2) - moved, 'AbsTol', 2e-3);
                for t = 0.354:0.002:0.480, [cmd, s] = step(s, t, in, P); end
                p = in.est.p_WB + legFK(cmd.q_des(4:6), 2);
                tc.verifyEqual(p(2), in.fh.p_touchdown(2, 2) + d * (d < 0 || d >= P.back_max), 'AbsTol', 2e-3);
            end
        end

        function lightlyLoadedLateFootStands(tc)
            % 45 N on it: below the contact flag, but it stands; 20 N is a bounce
            [P, s0, in] = setup();
            for f = [20 45]
                in.est.contact_prob(2) = max(f - 30, 0) / 30;
                [~, s] = step(s0, 0.302, in, P);
                [cmd, s] = step(s, 0.304, in, P);
                tc.verifyEqual(s.wait(2), f < 36);
                tc.verifyEqual(cmd.kp(4) == P.kp_stance, f > 36);
            end
        end

        function stanceHoldsTheFootWhenTheBodyLags(tc)
            % body 10 cm behind its reference: no feedback force on a foot that stands still
            [P, s, in] = setup();
            in.est.contact(2) = true;
            in.bref.p_now(1) = in.est.p_WB(1) + 0.10;
            [cmd, s] = step(s, 0.302, in, P);
            err = cmd.q_des(1:3) - in.est.q(1:3);
            tc.verifyLessThan(max(abs(P.kp_stance * err)), 0.5);
            % foot slid 3 cm back: the target is ahead of it
            in.est.p_feet(1, 1) = in.est.p_feet(1, 1) - 0.03;
            in.est.q(1:3) = legIK(in.est.p_feet(:, 1) - in.est.p_WB, 1);
            cmd = step(s, 0.304, in, P);
            p = legFK(cmd.q_des(1:3), 1) - legFK(in.est.q(1:3), 1);
            tc.verifyEqual(p(1), 0.03, 'AbsTol', 2e-3);
        end

        function trailingBodyIsPulledWithinTheFrictionLimit(tc)
            % body 10 cm behind: the feet push it forward, each inside the cone
            [P, s, in] = setup();
            in.est.contact(2) = true;
            F0 = groundForce(P, s, in);
            in.bref.p_now(1) = in.est.p_WB(1) + 0.10;
            F = groundForce(P, s, in);
            tc.verifyGreaterThan(sum(F(1, :)) - sum(F0(1, :)), 80);
            tc.verifyLessThanOrEqual(vecnorm(F(1:2, :)), P.mu * F(3, :) + 1);
        end

        function stanceStartsAtContactWithTheKeptTarget(tc)
            [P, s, in] = setup();
            [~, s] = step(s, 0.302, in, P);
            % the plan moves on to the next step, one riser lower
            in.fh.t_liftoff(2) = 3; in.fh.t_touchdown(2) = 3.3;
            in.fh.p_touchdown(3, 2) = in.fh.p_touchdown(3, 2) - 0.17;
            [~, s] = step(s, 0.35, in, P);
            tc.verifyTrue(s.wait(2));
            in.est.contact(2) = true;
            in.est.p_feet(:, 2) = s.p_tgt(:, 2) + [0.01; 0; 0];
            [cmd, s] = step(s, 0.352, in, P);
            tc.verifyFalse(s.wait(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
            tc.verifyEqual(s.p_st(1:2, 2), in.est.p_feet(1:2, 2), 'AbsTol', 1e-12);
            tc.verifyEqual(s.p_st(3, 2), s.p_tgt(3, 2) - P.td_preload, 'AbsTol', 1e-12);
        end

        function givesUpAfterTheLimit(tc)
            [P, s, in] = setup();
            [~, s] = step(s, 0.302, in, P);
            [cmd, s] = step(s, 0.302 + P.td_wait + 0.002, in, P);
            tc.verifyFalse(s.wait(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
        end

        function footOnTimeStartsStanceAtOnce(tc)
            [P, s, in] = setup();
            in.est.contact(2) = true;
            [cmd, s] = step(s, 0.302, in, P);
            tc.verifyFalse(s.wait(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
        end

        function loadComesInAndOutGradually(tc)
            % FL lands at 0.302 s and lifts off again at 1.0 s: no torque jumps,
            % and the other feet carry the rest of the weight meanwhile
            [P, s, in] = setup();
            in.est.contact(2) = true;
            in.fh.t_liftoff(2) = 1.0; in.fh.t_touchdown(2) = 1.3;
            T = 0.302:0.002:0.998; fz = zeros(numel(T), 4);
            for k = 1:numel(T)
                [cmd, s] = step(s, T(k), in, P);
                for i = 1:4
                    j = 3*i-2:3*i; f = -(legJac(in.est.q(j), i)' \ cmd.tau_ff(j)); fz(k, i) = f(3);
                end
            end
            tc.verifyLessThanOrEqual(fz(1, 2), P.load_rate * P.dt + 1);
            tc.verifyLessThanOrEqual(fz(end, 2), P.load_rate * P.dt + 1);
            tc.verifyLessThanOrEqual(max(abs(diff(fz(:, 2)))), 2 * P.load_rate * P.dt + 1);
            tc.verifyGreaterThan(fz(round(end / 2), 2), 100);
            tc.verifyEqual(sum(fz, 2), sum(fz(round(end / 2), :)) * ones(numel(T), 1), 'RelTol', 0.05);
        end

        function liftedFootsLoadGoesToTheOthers(tc)
            % The MPC still plans 200 N on FL when it lifts (its schedule is late):
            % the three standing feet must keep the body's force and roll moment.
            [P, s, in] = setup();
            in.est.contact(2) = true;
            in.est.com_W(1:2) = mean(in.est.p_feet(1:2, [1 3 4]), 2);
            in.fh.t_liftoff(2) = 1.0; in.fh.t_touchdown(2) = 1.5;
            for t = 0.302:0.002:0.998, [c0, s] = step(s, t, in, P); end
            W0 = wrench(c0, in, 1:4);
            W1 = wrench(step(s, 1.0, in, P), in, [1 3 4]);
            tc.verifyEqual(W1(3), W0(3), 'AbsTol', 20);
            tc.verifyEqual(W1(4:5), W0(4:5), 'AbsTol', 5);
            P.keep_wrench = false;                       % the case does test the rule
            W2 = wrench(step(s, 1.0, in, P), in, [1 3 4]);
            tc.verifyLessThan(W2(3), W0(3) - 100);
        end

        function mpcPlansOneStepAhead(tc)
            % FL lands between the first and second column: its force must be ready
            [P, ~, in] = setup();
            g = stubData('GaitScheduleBus');
            g.stance(:) = true; g.contact_horizon(:) = true; g.contact_horizon(2, 1) = false;
            in.bref.x_ref(:) = 0; in.bref.x_ref(4:6, :) = repmat(in.est.p_WB, 1, size(in.bref.x_ref, 2));
            f = controlWMpc(in.est, g, in.fh, in.bref, false(P.mpc.n_ia, 1), P);
            tc.verifyGreaterThan(f(3, 2), 50);
            P.mpc.lead = 0;
            f = controlWMpc(in.est, g, in.fh, in.bref, false(P.mpc.n_ia, 1), P);
            tc.verifyEqual(f(3, 2), 0, 'AbsTol', 1e-3);
        end

        function pairsOfFeetAreNotLimited(tc)
            % trot: two feet land together and must carry at once
            [P, s, in] = setup();
            in.est.contact(2) = true;
            s.t_st(3) = 0.302;
            in.fh.t_liftoff([1 4]) = 0.302; in.fh.t_touchdown([1 4]) = 0.602;   % the other pair lifts
            cmd = step(s, 0.302, in, P);
            f = -(legJac(in.est.q(4:6), 2)' \ cmd.tau_ff(4:6));
            tc.verifyGreaterThan(f(3), 100);
        end

        function footOnAnUnseenBoardStandsThere(tc)
            % FL meets the ground 4 cm above its foothold, 60 ms before the planned touchdown
            [P, s, in] = setup();
            in.est.contact(2) = true;
            [cmd, s] = step(s, 0.24, in, P);
            tc.verifyTrue(s.early(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
            tc.verifyEqual(s.p_st(:, 2), in.est.p_feet(:, 2) - [0; 0; P.td_preload], 'AbsTol', 1e-12);
            for t = 0.242:0.002:0.31, [cmd, s] = step(s, t, in, P); end       % and past the planned time
            tc.verifyFalse(s.early(2)); tc.verifyFalse(s.wait(2));
            tc.verifyEqual(s.p_st(3, 2), in.est.p_feet(3, 2) - P.td_preload, 'AbsTol', 1e-12);
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
        end

        function footThatOnlyBrushedABoardSwingsOn(tc)
            % the contact at 0.2 s is gone 10 ms later: the foot must not hang there until
            % the planned touchdown, nor get standing force in the air then
            [P, s, in] = setup();
            in.est.contact(2) = true;
            [~, s] = step(s, 0.2, in, P);
            tc.verifyTrue(s.early(2));
            in.est.contact(2) = false; in.est.contact_prob(2) = 0;
            for t = 0.202:0.002:0.214, [cmd, s] = step(s, t, in, P); end
            tc.verifyFalse(s.early(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_swing * ones(3, 1));
            p = legFK(cmd.q_des(4:6), 2) + in.est.p_WB;
            tc.verifyEqual(p, in.est.p_feet(:, 2), 'AbsTol', 0.02);              % no jump of the target
            for t = 0.216:0.002:0.302, [cmd, s] = step(s, t, in, P); end
            tc.verifyTrue(s.wait(2));                                            % and waits for the ground at the end
            tc.verifyLessThan(max(abs(cmd.tau_ff(4:6))), 20);
        end

        function standingFootThatLosesTheGroundIsLowered(tc)
            % FR slides off a board 5 cm high
            [P, s, in] = setup();
            in.est.contact(2) = true;
            for t = 0.302:0.002:0.40, [~, s] = step(s, t, in, P); end
            in.est.contact(1) = false; in.est.contact_prob(1) = 0; s.p_tgt(3, 1) = s.p_tgt(3, 1) - 0.05;
            for t = 0.402:0.002:0.412, [c1, s] = step(s, t, in, P); end
            tc.verifyTrue(s.wait(1));
            for t = 0.414:0.002:0.46, [c2, s] = step(s, t, in, P); end
            p1 = legFK(c1.q_des(1:3), 1); p2 = legFK(c2.q_des(1:3), 1);
            tc.verifyEqual(p1, in.est.p_feet(:, 1) - in.est.p_WB, 'AbsTol', 5e-3);
            tc.verifyEqual(p2(3) - p1(3), -P.v_lost * 0.048, 'AbsTol', 3e-3);
            in.est.contact(1) = true;
            [cmd, s] = step(s, 0.462, in, P);
            tc.verifyFalse(s.wait(1));
            tc.verifyEqual(cmd.kp(1:3), P.kp_stance * ones(3, 1));
        end

        function earlyContactOnStairsIsNotALanding(tc)
            % step up by a riser: a toe that brushes the edge keeps swinging
            [P, s, in] = setup();
            s.p_lo(3, 2) = s.p_tgt(3, 2) - 0.17;
            in.est.contact(2) = true;
            [cmd, s] = step(s, 0.24, in, P);
            tc.verifyFalse(s.early(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_swing * ones(3, 1));
        end

        function trotIsDampedMoreThanTheCrawl(tc)
            % body 0.1 m/s too fast to the left: braking force with the step times of each gait
            [P, s, in] = setup();
            in.est.contact(2) = true;
            f = zeros(1, 3); T = [0.30 0.25 0.25]; half = [0.54 0.25 0.30];     % crawl, trot, trot on stairs
            for j = 1:3
                in.fh.t_liftoff = 9 + half(j) * [0; 1; 1; 0]; in.fh.t_touchdown = in.fh.t_liftoff + T(j);
                in.est.v_WB = zeros(3, 1); W0 = wrench(step(s, 0.302, in, P), in, 1:4);
                in.est.v_WB = [0; 0.1; 0]; W1 = wrench(step(s, 0.302, in, P), in, 1:4);
                f(j) = W0(2) - W1(2);
            end
            tc.verifyEqual(f(2) / f(1), P.qp.Kd_pos_trot(2) / P.qp.Kd_pos(2), 'RelTol', 0.15);
            tc.verifyEqual(f(3), f(1), 'RelTol', 0.01);
        end

        function stretchedStandingLegPullsTheBodyBack(tc)
            % body moving forward and up, 5 cm below its reference; FR stands 0.4 m behind its hip
            [P, ~, in] = setup(); s = controlWInit(); in.est.contact(:) = true; in.fh.t_liftoff(2) = 9; in.fh.t_touchdown(2) = 9.3;
            in.est.p_feet(3, 2) = in.est.p_feet(3, 1); in.est.v_WB = [0.4; 0; 0.3]; in.bref.p_now = in.est.p_WB + [0; 0; 0.05];
            off = P; off.k_leg = 0; Fz = zeros(2);
            for k = 1:2
                [~, s1] = step(s, 0.1, in, P); a = step(s1, 0.102, in, P); [~, s2] = step(s, 0.1, in, off); b = step(s2, 0.102, in, off);
                Wa = wrench(a, in, 1:4); Wb = wrench(b, in, 1:4); Fz(:, k) = [Wa(3); Wb(3)];
                in.est.p_feet(1, 1) = in.est.p_feet(1, 1) - 0.4;
            end
            tc.verifyEqual(Fz(1, 1), Fz(2, 1), 'AbsTol', 1e-6);           % short legs: nothing changes
            tc.verifyLessThan(Fz(1, 2), Fz(2, 2) - 100);
        end

        function baselineDIsUnchanged(tc)
            tc.verifyEqual(controlDParams().td_wait, 0);
            tc.verifyFalse(controlDParams().stance_meas);
            [~, s, in] = setup();
            P = controlDParams();
            [cmd, ~, s] = controlDStep(rmfield(s, 'iA_qp'), 0.302, in.est, in.mission, in.fh, in.bref, in.post, P);
            tc.verifyFalse(s.wait(2));
            tc.verifyEqual(cmd.kp(4:6), P.kp_stance * ones(3, 1));
        end
    end
end

function [P, s, in] = setup()
% Standing robot, FL at the end of a swing (0 to 0.3 s), 4 cm above the ground.
persistent P0                            % building the robot model takes about a minute
if isempty(P0), P0 = controlWParams(); end
P = P0;
s = controlWInit();
in.est = stubData('RobotStateBus'); in.mission = stubData('MissionCmdBus');
in.fh = stubData('FootholdPlanBus'); in.bref = stubData('BodyRefBus'); in.post = stubData('PostureRefBus');
in.bref.p_now = in.est.p_WB; in.bref.q_now = [1; 0; 0; 0];
in.est.contact = true(4, 1);
for i = 1:4, in.est.p_feet(:, i) = in.est.p_WB + legFK(in.est.q(3*i-2:3*i), i); end
in.est.com_W = in.est.p_WB;
in.fh.p_touchdown = in.est.p_feet;
in.fh.t_liftoff = [9; 0; 9; 9]; in.fh.t_touchdown = [9.3; 0.3; 9.3; 9.3];
[~, s] = step(s, 0.1, in, P);
in.est.contact(2) = false;
in.est.contact_prob(2) = 0;
in.est.p_feet(3, 2) = in.est.p_feet(3, 2) + 0.04;
[~, s] = step(s, 0.298, in, P);
end

function F = groundForce(P, s, in)
% Force of the ground on each foot from the whole joint command (PD and feedforward).
cmd = step(s, 0.302, in, P);
F = zeros(3, 4);
for i = 1:4
    j = 3*i-2:3*i;
    tau = cmd.tau_ff(j) + cmd.kp(j) .* (cmd.q_des(j) - in.est.q(j)) + cmd.kd(j) .* (cmd.qd_des(j) - in.est.qd(j));
    F(:, i) = -(legJac(in.est.q(j), i)' \ tau(:));       % base level: base axes = W
end
end

function W = wrench(cmd, in, legs)
% Force and moment about the CoM that the standing feet are asked for (base level).
W = zeros(6, 1);
for i = legs
    j = 3*i-2:3*i; f = -(legJac(in.est.q(j), i)' \ cmd.tau_ff(j));
    W = W + [f; cross(in.est.p_feet(:, i) - in.est.com_W, f)];
end
end

function [cmd, s] = step(s, t, in, P)
[cmd, ~, s] = controlDStep(s, t, in.est, in.mission, in.fh, in.bref, in.post, P, repmat([0; 0; 200], 1, 4));
end
