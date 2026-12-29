function [ee, g] = placePlan(g, t, est, spot, K, ee)
%PLACEPLAN TCP path that puts the cup back where it was picked up, standing.
%   spot = [x; y; h]: grip point of the pick-up, x y in W, h its height above the
%   mean of the feet. Over a mission the estimated height drifts by 15 to 22 mm;
%   the feet stand on the same floor both times, so h does not drift.
%     0 above: K.h_above over the spot, hand upright (TCP x away from the base);
%     1 down to K.gap above it; 2 at rest for K.t_rest;
%       only with the hand within K.tol of the spot, else it goes on holding the cup;
%     3 open: held there until the gripper has been open for K.t_open;
%     4 back K.d_back, away from the cup; 5 up K.h_up; then 6 done.
%   Each move is a minimum-jerk blend. Until the cup stands the arm task stays
%   CARRY_CUP, which keeps the body's motion and the water's swing out of the cup:
%   with GRASP from the start, a last step of the body reached the cup at 0.2 m/s and
%   it spilled. From phase 3 on GRASP with ee.t_hit = 2: gripper open (as graspPlan).
%#codegen
if ~g.init
    g.init = true;
    g.phase = 0; g.t0 = t; g.t_open = 0;
    g.p0 = est.p_tcp(:); g.q0 = est.q_tcp(:);
    d = spot(1:2) - est.p_WB(1:2);
    g.a = [d / max(norm(d), 1e-6); 0];
    g.p1 = [spot(1); spot(2); spot(3) + mean(est.p_feet(3, :)) + K.h_above];
    yaw = atan2(g.a(2), g.a(1));
    g.q1 = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
end
dur = [K.t_above, K.t_down, K.t_rest, inf, K.t_back, K.t_up, inf];
if g.phase == 3 && est.gripper_q > K.open, g.t_open = g.t_open + K.dt; end
there = norm(est.p_tcp(:) - g.p1) < K.tol;    % else the hand is not where it should be (joint stop): keep the cup
if (t - g.t0 >= dur(g.phase + 1) && (g.phase ~= 2 || there)) || (g.phase == 3 && g.t_open >= K.t_open)
    g.phase = g.phase + 1;
    g.t0 = t; g.p0 = g.p1; g.q0 = g.q1;
    if g.phase == 1
        g.p1 = g.p1 - [0; 0; K.h_above - K.gap];
    elseif g.phase == 4
        g.p1 = g.p1 - K.d_back * g.a;
    elseif g.phase == 5
        g.p1 = g.p1 + [0; 0; K.h_up];
    end
end
T = dur(g.phase + 1);
u = 1;
if isfinite(T), u = min(max((t - g.t0) / T, 0), 1); else, T = 1; end
b = u^3 * (10 - 15 * u + 6 * u^2);
if g.phase < 3, ee.task = EeTask.CARRY_CUP; else, ee.task = EeTask.GRASP; end
ee.p = g.p0 + b * (g.p1 - g.p0);
q1 = g.q1; if g.q0' * q1 < 0, q1 = -q1; end
q = g.q0 + b * (q1 - g.q0);                 % small turn: normalised blend
ee.q = q / norm(q);
ee.twist = [30 * u^2 * (1 - u)^2 / T * (g.p1 - g.p0); zeros(3, 1)];
ee.acc = [60 * u * (1 - u) * (1 - 2 * u) / T^2 * (g.p1 - g.p0); zeros(3, 1)];
ee.t_hit = 2 * double(g.phase >= 3);
end
