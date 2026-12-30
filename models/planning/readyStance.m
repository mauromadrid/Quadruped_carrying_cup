function [want, s] = readyStance(s, t, want, busy, est, p_nom, K)
%READYSTANCE Wide and long stance at the table (table tennis returns).
%   [want, s] = readyStance(s, t, want, busy, est, p_nom, K): the robot steps in
%   place (gait 1) until its feet stand K.wide and K.long further out than p_nom (3x4, base
%   frame, already widened), then stands (gait 0). The body can then shift further
%   for a ball without tipping. busy: a ball is coming, stay as it is.
%   Steps again only when a foot is more than K.st_again off, at most K.st_T each time.
%   s: struct on (stepping), t0 (start of the steps).
%#codegen
yaw = atan2(2 * (est.q_WB(1) * est.q_WB(4) + est.q_WB(2) * est.q_WB(3)), 1 - 2 * (est.q_WB(3)^2 + est.q_WB(4)^2));
Rz = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
f = Rz' * (est.p_feet(1:2, :) - repmat(mean(est.p_feet(1:2, :), 2), 1, 4));     % feet about their middle
n = p_nom(1:2, :) - repmat(mean(p_nom(1:2, :), 2), 1, 4);
off = max(abs(f(:) - n(:)));
if s.on
    if (off < K.st_ok && all(est.contact(:)) && t - s.t0 > 0.5) || t - s.t0 > K.st_T, s.on = false; end
elseif ~busy && off > K.st_again && t - s.t0 > K.st_T + 0.5
    s.on = true; s.t0 = t;
end
if s.on, want = 1; end
end
