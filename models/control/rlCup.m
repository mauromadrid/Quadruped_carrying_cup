function [ee, fh, s] = rlCup(s, t, est, ee, fh, P)
%RLCUP Cup path (CARRY_CUP) for the learned leg controller (rlLegs).
%   The planner's cup path follows the planner's own body path, which the learned
%   legs do not walk: the arm was stretched to its stop and the water lost. Here
%   cupPlan runs again, every P.dt, on the smoothed measured body path (a critically
%   damped second-order follower, P.w_ref, no lag at constant speed).
%   While the arm unfolds the reference stands still: the wrist crosses the axis of
%   joint 1, where 2 mm sideways swing that joint (27 mm of water swing otherwise).
%   s.go: the arm has reached the carry position (true without a cup).
%   The arm's loosening at planned landings (fh.t_touchdown) is switched off:
%   the learned gait has no plan.
%#codegen
if ee.task ~= EeTask.CARRY_CUP
    s.go = true; s.cup_on = false;
    return
end
if ~s.cup_on
    s.cup_on = true; s.go = false; s.cup_next = t; s.e = ee; s.cup = cupPlanInit();
    s.x = [est.p_WB(:); yawOf(est.q_WB)]; s.v = zeros(4, 1);
end
if s.on, fh.t_touchdown(:) = -1; end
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
