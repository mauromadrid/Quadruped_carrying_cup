function tau = legLimit(tau, q, qd, gB, leg, L)
%LEGLIMIT Joint torques of a leg without ground contact, kept inside its speed and angle limits.
%   Solves  min |qdd - qdd0|^2  s.t.  lo <= qdd <= hi  for the joint
%   accelerations, qdd0 those the torques tau would give (legDyn), and turns the
%   result back into torques. Each limit is a control barrier:
%     speed  qdd <=  L.k_v (L.v - qd)                         (and mirrored)
%     angle  qdd <= -2 L.k_q qd + L.k_q^2 (L.q_max - q)       (and mirrored)
%   so a joint may approach a limit but slows down in time. The bounds are
%   simple and the weights diagonal: the QP's solution is a clamp. Where the two
%   disagree the angle wins (it needs the braking).
%   gB = R' [0; 0; g], base axes; L: controlWParams P.lim.
%#codegen
[M, Gm] = legDyn(q, leg);
b = L.b .* qd + Gm * gB;
qdd = M \ (tau - b);
hi = L.k_v * (L.v - qd);
lo = -L.k_v * (L.v + qd);
qh = -2 * L.k_q * qd + L.k_q^2 * (L.q_max - q);
ql = -2 * L.k_q * qd + L.k_q^2 * (L.q_min - q);
x = min(max(qdd, lo), hi);
x = min(max(x, ql), qh);
if any(x ~= qdd)
    tau = M * x + b;
end
end
