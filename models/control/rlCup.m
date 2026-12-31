function [ee, fh, s] = rlCup(s, t, est, ee, fh, P)
%RLCUP Cup path (CARRY_CUP) for the learned leg controller (rlLegs).
%   The planner's cup path follows the planner's own body path, which the learned
%   legs do not walk: the arm was stretched to its stop and the water lost. Here
%   cupPlan runs again, every P.dt, on the smoothed measured body path (a critically
%   damped second-order follower, P.w_ref, no lag at constant speed).
%   While the arm unfolds the reference stands still: the wrist crosses the axis of
%   joint 1, where 2 mm sideways swing that joint (27 mm of water swing otherwise).
%   s.go: the arm has reached the carry position (true without a cup).
%   Once controller W has the legs back, the cup moves over to the planner's path within
%   P.t_cup: W walks the planner's body path (with this one the cup overshot and the water
%   rose 14 mm instead of 3), and the put-down (placePlan) comes from the planner too.
%   The arm's loosening at planned landings (fh.t_touchdown) is switched off:
%   the learned gait has no plan.
%#codegen
if ee.task ~= EeTask.CARRY_CUP
    s.go = true; s.cup_on = false; s.rel = false; s.led = false;
    return
end
if ~s.cup_on
    s.cup_on = true; s.go = false; s.cup_next = t; s.e = ee; s.cup = cupPlanInit();
    s.x = [est.p_WB(:); yawOf(est.q_WB)]; s.v = zeros(4, 1);
end
if s.on
    fh.t_touchdown(:) = -1; s.led = true;
    if s.rel, s.rel = false; s.cup_on = false; end          % the learned legs again: from the start
elseif s.led                                                % the legs were given back
    s.led = false; s.rel = true; s.t_rel = t; s.dp = s.e.p(:) - ee.p(:); s.q0 = s.e.q(:);
end
if s.rel
    if t - s.t_rel >= P.t_cup, return, end                  % the planner's path as it is
    if t >= s.cup_next - 1e-6
        s.cup_next = s.cup_next + P.dt; T = P.t_cup;
        u = min(max((t - s.t_rel) / T, 0), 1); b = 1 - u^3 * (10 - 15 * u + 6 * u^2);
        s.e = ee; s.e.p(:) = ee.p(:) + b * s.dp;
        s.e.twist(1:3) = ee.twist(1:3) - 30 * u^2 * (1 - u)^2 / T * s.dp;
        s.e.acc(1:3) = ee.acc(1:3) - 60 * u * (1 - u) * (1 - 2 * u) / T^2 * s.dp;
        q0 = s.q0; if q0' * ee.q(:) < 0, q0 = -q0; end
        q1 = b * q0 + (1 - b) * ee.q(:); s.e.q(:) = q1 / norm(q1);
    end
    ee = s.e;
    return
end
if t >= s.cup_next - 1e-6
    s.cup_next = s.cup_next + P.dt; q = est.q_WB(:);
    pitch = -asin(min(max(2 * (q(1) * q(3) - q(4) * q(2)), -1), 1));         % nose up positive
    if s.go
        e = [est.p_WB(:); yawOf(q)] - s.x; e(4) = atan2(sin(e(4)), cos(e(4)));
        s.x = s.x + P.dt * (s.v + 2 * P.w_ref * e);
        s.v = s.v + P.dt * P.w_ref^2 * e;
    end
    [s.e, s.cup] = cupPlan(s.cup, t, est, s.x(1:3), s.v(1:3), s.x(4), s.v(4), pitch, P.cup, s.e);
    s.go = s.cup.ready;
end
ee = s.e;
end

function y = yawOf(q)
y = atan2(2 * (q(1) * q(4) + q(2) * q(3)), 1 - 2 * (q(3)^2 + q(4)^2));
end
