function r = strikeSolve(p, v, tgt, T, ph, q0, pB, RB, K, B, qs, vs, Ts, wb)
%STRIKESOLVE Blade and joint state that returns a ball to a target point.
%   r = strikeSolve(p, v, tgt, T, ph, q0, pB, RB, K, B): the ball (centre p,
%   velocity v, W) shall fly to tgt in T seconds (drag model). The impact law
%   (contracts 5.3) with the blade moving along its normal n gives
%     v_out - e_t v_in = parallel to n,  vpn = n' (v_out + e v_in) / (1 + e).
%   ph: angle of the hand about the blade normal (0: to the left). The joint
%   angles come from armIkStep (start q0, K.ik_iter steps), the joint speeds are
%   the smallest that give the blade centre the velocity vpn n: the hand may
%   turn during the swing. Holding it still leaves the Z1 only 0.4 to 0.8 m/s.
%   r: ok, q, qd (6x1), p, R (TCP, W), twist (TCP point at the blade centre
%   [v; w], W), n, vpn, v_out, cost (largest joint speed on the swing over
%   its limit, plus a penalty near the joint limits; Inf if not reachable).
%   qs, vs, Ts (optional): joint state the swing goes on from and the time left
%   for it; default: from rest at K.q_ready in K.T_sw.
%   wb (optional): spin of the ball (rad/s, W). The rubber then turns part of it into
%   speed along the blade (paddleBounce), and the return flies with the spin it leaves
%   with; blade normal and speed are found by iteration.
%#codegen
vo = (tgt - p) / T + [0; 0; 0.5 * 9.81 * T];
for k = 1:3
    w = ballFlight(p, vo, T, B.kd);
    vo = vo + (tgt - w) / T;
end
n = vo - B.e_t * v;
n = n / norm(n);
vpn = n' * (vo + B.e * v) / (1 + B.e);
if nargin > 13 && K.spin > 0
    for k = 1:12
        [v1, w1] = paddleBounce(v, wb, n, vpn * n, B);
        pe = ballFlightSpin(p, vo, w1, T, B);
        vo = vo + (tgt - pe) / T;                    % start speed that hits the target with the spin after the hit
        dt = v1 - v; dt = dt - (n' * dt) * n;        % what friction adds along the blade
        nn = vo - v - dt;
        n = n + 0.7 * (nn / norm(nn) - n); n = n / norm(n);
        vpn = vpn + 0.8 * n' * (vo - v1) / (1 + B.e);  % blade speed until the ball leaves as fast as it should
    end
end
yaw = atan2(RB(2, 1), RB(1, 1));
u = [-sin(yaw); cos(yaw); 0];
u = u - (n' * u) * n; u = u / norm(u);
x = cos(ph) * u + sin(ph) * cross(n, u);
R = [x, cross(n, x), n];
off = K.offset(:);
c = p - B.r * n;                          % blade centre at the hit
pT = c - R * off;
pD = RB' * (pT - pB);
RD = RB' * R;
q = q0;
for k = 1:K.ik_iter
    q = armIkStep(q, pD, RD, zeros(3, 1), zeros(3, 1), K.tcp, 1);
    q = min(max(q, K.q_min), K.q_max);
end
[pc, Rc, J] = armFk(q, K.tcp + off);
Jv = J(1:3, :);
qd = Jv' * ((Jv * Jv' + 1e-6 * eye(3)) \ (RB' * n * vpn));
mg = min(min(q - K.q_min), min(K.q_max - q));
r.ok = norm(pc - RB' * (c - pB)) < 4e-3 && Rc(:, 3)' * RD(:, 3) > cos(0.02) && vpn > 0;
r.q = q; r.qd = qd;
r.p = pT; r.R = R;
r.twist = [vpn * n; RB * (J(4:6, :) * qd)];
r.n = n; r.vpn = vpn; r.v_out = vo;
r.cost = max(abs(qd)) / K.w_max;
% fastest joint on the way: quintic from (qs, vs) in Ts (swingRef)
if nargin < 13, qs = K.q_ready; vs = zeros(6, 1); Ts = K.T_sw; end
d = q - qs;
c3 = (20 * d - (8 * qd + 12 * vs) * Ts) / (2 * Ts^3); c4 = (-30 * d + (14 * qd + 16 * vs) * Ts) / (2 * Ts^4); c5 = (12 * d - 6 * (qd + vs) * Ts) / (2 * Ts^5);
for k = 2:9
    u = 0.1 * k * Ts;
    r.cost = max(r.cost, max(abs(vs + 3 * c3 * u^2 + 4 * c4 * u^3 + 5 * c5 * u^4)) / K.w_max);
end
r.cost = r.cost + K.k_mg * max(0, 1 - mg / K.mg);
if ~r.ok, r.cost = inf; end
end
