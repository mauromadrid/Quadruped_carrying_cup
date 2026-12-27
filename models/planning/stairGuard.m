function [st, g] = stairGuard(g, st, pFeet, standing, P)
%STAIRGUARD Reject a stair model that cannot be true; keep the last good one.
%   [st, g] = stairGuard(g, st, pFeet, standing, P): g guard state
%   (stairGuardInit), st StairModelBus from perception, pFeet 3x4 foot centres
%   (W), standing 4x1 true for a foot on the ground, P planning parameters.
%   A model is rejected if
%   1. the ground it gives where a foot stands, or last stood, is more than P.guard.dz_foot
%      from the height of that foot (feet close to a step edge do not count). Only feet with
%      contact at that moment were compared before: with both front feet nearly unloaded for
%      20 ms a flight cut off below them passed, was kept as the last good one, and the
%      robot fell (mission, S17 up with the cup, EKF seed 8), or
%   2. one of its steps lies outside the interval of the step heights measured
%      so far: mean +- max(P.guard.n_sig * spread, P.guard.dz_min), from the
%      accepted model with the most steps.
%   g.dz_max: largest height change of one foothold, the top of that interval
%   (P.guard.riser_max until two steps have been measured).
%#codegen
for i = 1:4
    if standing(i), g.p_stood(:, i) = pFeet(:, i); g.stood(i) = true; end
end
if st.detected && st.n_steps >= 1
    n = double(st.n_steps);
    u = st.direction(:);
    ok = true;
    for i = 1:4
        if ~g.stood(i), continue, end
        a = g.p_stood(1:2, i)' * u;
        z = st.landing_z(1); edge = false;
        for k = 1:n
            d = a - 0.5 * (st.nosing(1:2, 1, k) + st.nosing(1:2, 2, k))' * u;
            if d >= 0, z = z + st.riser_h(k); end
            edge = edge || abs(d) < P.guard.edge;
        end
        if ~edge && abs(g.p_stood(3, i) - P.r_foot - z) > P.guard.dz_foot
            ok = false;
        end
    end
    if g.n >= 2
        ok = ok && all(abs(st.riser_h(1:n) - g.mean) <= g.half);
    end
    if ok
        g.held = st;
        if n >= 2 && n >= g.n
            g.n = n;
            g.mean = sum(st.riser_h(1:n)) / n;
            sig = sqrt(sum((st.riser_h(1:n) - g.mean) .^ 2) / (n - 1));
            g.half = max(P.guard.n_sig * sig, P.guard.dz_min);
            g.dz_max = g.mean + g.half;
        end
    else
        g.rejected = g.rejected + 1;
        st = g.held;
    end
end
end
